#pragma once
// Tube-constrained waypoint following (withduong.com/research/wp-follow-mp):
// the robot must stay inside tubes around the waypoint
// polyline; vertices are grouped by their next waypoint and later waypoints
// get exponentially larger weights. Standard library only.

#include "le_planners/algo/geometry2d.hpp"
#include "le_planners/algo/penalized_selector.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct FollowTubeOptions
    {
        double reach_tolerance     = 1.0;
        double weight_base         = 100000000.0;
        double select_penalty      = 0.99;
        double prob_select_nearest = 0.9;
        int    extend_min_steps    = 40;
        int    extend_max_steps    = 80;
        double min_dist_one_step   = 0.5;  // vehicle's minimum distance per step (sets extension length)
    };

    template <Vehicle V>
    class FollowTube
    {
    public:
        struct Group
        {
            double           weight = 0;
            std::vector<int> vids;
        };
        TreeObserver observer;

        /// `waypoints[i]` = centre and tube radius of waypoint i.
        FollowTube(V& vehicle, std::vector<Disc> waypoints, FollowTubeOptions opt = {})
            : vehicle_(vehicle), wpts_(std::move(waypoints)), opt_(opt), groups_(opt.select_penalty, kEpsilon)
        {
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(wpts_.empty())
                return PlanStatus::kFailed;
            if(tree_.Size() == 0)
            {
                if(!vehicle_.IsStateValid() || AddVertex(kNone) == kNone)
                    return PlanStatus::kInvalidStart;
            }
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
            {
                Group* g = groups_.SelectMax();
                if(!g)
                    return PlanStatus::kFailed;
                const int    gid    = GroupId(*g);
                const Point2 target = Sample(gid, rng);
                const int    vid    = SelectVertex(*g, target, rng);
                Extend(vid, target, rng);
                groups_.Penalize(*g);
            }
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        [[nodiscard]] bool        Solved() const { return solved_ != kNone; }
        [[nodiscard]] const Tree& GetTree() const { return tree_; }
        [[nodiscard]] Trajectory  Solution() const { return Solved() ? ExtractTrajectory(tree_, solved_) : Trajectory{}; }
        [[nodiscard]] const std::vector<Disc>& Waypoints() const { return wpts_; }

    private:
        [[nodiscard]] int N() const { return static_cast<int>(wpts_.size()); }

        int GroupId(const Group& g) const
        {
            for(const auto& [k, other] : groups_.Groups())
                if(&other == &g)
                    return k;
            return 0;
        }

        [[nodiscard]] double Weight(const int i) const
        {
            if(N() <= 1)
                return 1;  // a single waypoint
            return std::pow(opt_.weight_base, static_cast<double>(i) / (N() - 1));
        }
        [[nodiscard]] bool Reached(const int i, const Point2& p) const
        {
            return PointDistanceSquared(wpts_[static_cast<std::size_t>(i)].Center(), p) <=
                   opt_.reach_tolerance * opt_.reach_tolerance;
        }
        [[nodiscard]] bool IsInside(const int i, const Point2& p) const
        {
            const auto& w = wpts_[static_cast<std::size_t>(i)];
            if(i == 0)
                return PointDistanceSquared(p, w.Center()) <= w.radius * w.radius;
            return PointSegmentDistanceSquared(p, wpts_[static_cast<std::size_t>(i - 1)].Center(), w.Center()) <=
                   w.radius * w.radius;
        }
        Point2 Sample(const int i, Rng& rng) const
        {
            const auto& w = wpts_[static_cast<std::size_t>(std::min(i, N() - 1))];
            if(UniformReal(rng) < 0.1)
                return SamplePointInCircle(rng, w.x, w.y, opt_.reach_tolerance);
            return SamplePointInCircle(rng, w.x, w.y, w.radius);
        }
        int SelectVertex(const Group& g, const Point2& target, Rng& rng) const
        {
            if(UniformReal(rng) < 1 - opt_.prob_select_nearest)
                return g.vids[static_cast<std::size_t>(UniformInt(rng, 0, static_cast<long>(g.vids.size()) - 1))];
            int    best  = g.vids.front();
            double dbest = kInfinity;
            for(const int v : g.vids)
            {
                const double d = PointDistance(target, XY(tree_[v].cfg));
                if(d < dbest)
                {
                    dbest = d;
                    best  = v;
                }
            }
            return best;
        }
        void Extend(const int vid, const Point2& target, Rng& rng)
        {
            const double d        = PointDistance(XY(tree_[vid].cfg), target);
            const int    nr_steps = static_cast<int>(d / opt_.min_dist_one_step) +
                                 static_cast<int>(UniformInt(rng, opt_.extend_min_steps, opt_.extend_max_steps));
            int parent = vid;
            vehicle_.SetState(tree_[vid].state);
            vehicle_.StartSteerToPosition(rng);
            for(int i = 0; i < nr_steps && !Solved(); ++i)
            {
                vehicle_.SteerToPosition(target, rng);
                vehicle_.SimulateOneStep(rng);
                if(!vehicle_.IsStateValid())
                    return;
                const int vnew = AddVertex(parent);
                if(vnew == kNone)
                    return;
                if(HasReachedPosition(vehicle_, target, opt_.reach_tolerance))
                    return;
                parent = vnew;
            }
        }
        int AddVertex(const int parent)
        {
            TreeVertex v;
            v.state    = vehicle_.GetState();
            v.cfg      = vehicle_.GetCfg();
            v.parent   = parent;
            v.time     = parent >= 0 ? tree_[parent].time + 1 : 0;
            int next   = parent >= 0 ? next_wpt_[static_cast<std::size_t>(parent)] : 0;
            const auto p = XY(v.cfg);
            if(next < N() && Reached(next, p))
                ++next;
            else if(next < N() && !IsInside(next, p))
                return kNone;
            tree_.vertices.push_back(std::move(v));
            next_wpt_.push_back(next);
            const int vid = tree_.Size() - 1;
            auto&     gs  = groups_.Groups();
            auto      it  = gs.find(next);
            if(it == gs.end())
                it = gs.emplace(next, Group{Weight(next), {}}).first;
            it->second.vids.push_back(vid);
            if(next >= N())
                solved_ = vid;
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        V&                             vehicle_;
        std::vector<Disc>              wpts_;
        FollowTubeOptions              opt_;
        PenalizedSelector<int, Group>  groups_;
        Tree                           tree_;
        std::vector<int>               next_wpt_;
        int                            solved_ = kNone;
    };
}
