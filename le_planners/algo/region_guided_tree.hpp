#pragma once
// Abstraction-guided tree expansion: roadmap regions are weighted by their
// roadmap distance to the goal and penalised on selection, so the motion tree
// follows the roadmap towards the goal.
//
// Paper: [IROS14] Guiding Sampling-Based Tree Search for Motion Planning with Dynamics
// via Probabilistic Roadmap Abstractions, IROS 2014 (docs/papers/le2014.pdf)
//
// Standard library only.

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/roadmap.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct RegionGuidedOptions
    {
        ExtendParams extend{};
        double       goal_bias               = 0.05;
        double       select_penalty          = 0.85;
        double       min_weight              = kEpsilon;
        double       heuristic_exponent      = 8;
        double       prob_select_nearest     = 0.9;
        double       prob_follow_region_path = 0.9;   // coin < this (and >= goal_bias) samples along the region path
        int          region_lookahead        = 10;    // sample among the next path regions [1, lookahead]
        double       sample_tol              = 5;     // radius hint when sampling inside a path region
        double       goal_factor             = 1.0;   // goal reached when distance < goal_factor * radius
    };

    template <Vehicle V>
    class RegionGuidedTree
    {
    public:
        struct RegionData
        {
            std::vector<int> vids;
            double           weight = 0;
        };

        /// Extra validity hook: (tree, parent vid, child time) -> accept?
        std::function<bool(const Tree&, int parent, int time)> extra_valid;
        /// Called when a vertex reaches the goal: return false to reject the solution.
        std::function<bool(const Tree&, int vid)> accept_solution;
        TreeObserver                               observer;

        RegionGuidedTree(V& vehicle, const Roadmap& roadmap, const int goal_index, Disc goal, RegionGuidedOptions opt = {})
            : vehicle_(vehicle), roadmap_(roadmap), gid_(goal_index), goal_(goal), opt_(opt)
        {
        }

        bool Initialize()
        {
            if(!vehicle_.IsStateValid())
                return false;
            return AddVertex(kNone) != kNone;
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0 && !Initialize())
                return PlanStatus::kInvalidStart;
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
                if(!Iterate(rng))
                    return PlanStatus::kFailed;
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        /// One selection + extension. False if there is nothing to select.
        bool Iterate(Rng& rng)
        {
            int         rid  = kNone;
            RegionData* data = SelectRegion(&rid);
            if(!data)
                return false;
            const Cfg target = SelectTarget(rid, rng);
            const int vid    = SelectVertex(*data, target, rng);
            ExtendFrom(vehicle_, tree_, vid, XY(target), opt_.extend, rng,
                       [&](const int parent) { return AddVertex(parent); }, [&] { return Solved(); });
            data->weight *= opt_.select_penalty;
            if(data->weight <= opt_.min_weight)
                for(auto& [k, d] : regions_)
                    d.weight /= opt_.select_penalty;
            return true;
        }

        [[nodiscard]] bool        Solved() const { return solved_ != kNone; }
        [[nodiscard]] int         SolvedVertex() const { return solved_; }
        [[nodiscard]] const Tree& GetTree() const { return tree_; }
        [[nodiscard]] Trajectory  Solution() const { return Solved() ? ExtractTrajectory(tree_, solved_) : Trajectory{}; }

    private:
        RegionData* SelectRegion(int* key)
        {
            RegionData* sel  = nullptr;
            double      wmax = -kInfinity;
            for(auto& [k, d] : regions_)
                if(!d.vids.empty() && d.weight >= wmax)  // >=: later regions win ties
                {
                    wmax = d.weight;
                    sel  = &d;
                    *key = k;
                }
            return sel;
        }

        /// Keeps the sampled heading and only overwrites x, y.
        Cfg SelectTarget(const int rid, Rng& rng)
        {
            Cfg          target = vehicle_.SampleCfg(rng);
            const double coin   = UniformReal(rng);
            const auto&  path   = roadmap_.PathToGoal(rid, gid_);
            if(coin < opt_.goal_bias)
            {
                target[0] = goal_.x;
                target[1] = goal_.y;
            }
            else if(coin < opt_.prob_follow_region_path && path.size() > 1)
            {
                const int    n   = static_cast<int>(path.size());
                const int    end = std::min(opt_.region_lookahead, n - 1);
                const int    r   = path[static_cast<std::size_t>(UniformInt(rng, 1, end))];
                const Point2 p   = roadmap_.sample_in_region(r, opt_.sample_tol, rng);
                target[0]        = p[0];
                target[1]        = p[1];
            }
            return target;
        }

        int SelectVertex(const RegionData& d, const Cfg& target, Rng& rng) const
        {
            if(UniformReal(rng) < 1 - opt_.prob_select_nearest)
                return d.vids[static_cast<std::size_t>(UniformInt(rng, 0, static_cast<long>(d.vids.size()) - 1))];
            int    best  = d.vids.front();
            double dbest = kInfinity;
            for(const int v : d.vids)
            {
                const double dist = vehicle_.DistanceCfg(target, tree_[v].cfg);
                if(dist < dbest)
                {
                    dbest = dist;
                    best  = v;
                }
            }
            return best;
        }

        double RegionWeight(const int rid) const
        {
            const double dmax = roadmap_.MaxDistToGoal(gid_);
            const double dmin = roadmap_.MinDistToGoal(gid_);
            const double d    = roadmap_.DistToGoal(rid, gid_);
            double       w    = d > dmax ? 0 : (dmax - d) / (dmax - dmin);
            constexpr double kAlpha = 100000;
            constexpr double kEps   = 0.00000000001;
            w = kEps + (1 - kEps) * w;
            w = kAlpha * std::pow(w, opt_.heuristic_exponent);
            return std::max(w, opt_.min_weight);
        }

        int AddVertex(const int parent)
        {
            TreeVertex v;
            v.state  = vehicle_.GetState();
            v.cfg    = vehicle_.GetCfg();
            v.parent = parent;
            v.time   = parent >= 0 ? tree_[parent].time + 1 : 0;
            v.region = roadmap_.Locate(XY(v.cfg));
            if(v.region < 0 || !roadmap_.regions[static_cast<std::size_t>(v.region)].valid)
                return kNone;
            if(extra_valid && parent >= 0 && !extra_valid(tree_, parent, v.time))
                return kNone;
            if(parent >= 0)
                v.g_cost = tree_[parent].g_cost + vehicle_.DistanceCfg(v.cfg, tree_[parent].cfg);
            const int rid = v.region;
            tree_.vertices.push_back(std::move(v));
            const int vid = tree_.Size() - 1;

            if(PointDistance(XY(tree_[vid].cfg), goal_.Center()) < opt_.goal_factor * goal_.radius &&
               (!accept_solution || accept_solution(tree_, vid)))
                solved_ = vid;

            auto it = regions_.find(rid);
            if(it == regions_.end())
                it = regions_.emplace(rid, RegionData{{}, RegionWeight(rid)}).first;
            it->second.vids.push_back(vid);
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        V&                         vehicle_;
        const Roadmap&             roadmap_;
        int                        gid_;
        Disc                       goal_;
        RegionGuidedOptions        opt_;
        Tree                       tree_;
        std::map<int, RegionData>  regions_;
        int                        solved_ = kNone;
    };
}
