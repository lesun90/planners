#pragma once
// RRT* (Karaman & Frazzoli, "Sampling-based algorithms for optimal motion
// planning", IJRR 2011), k-nearest variant. An anytime planner: it keeps
// improving its solution until the termination condition.
//
// RRT* needs an exact local planner, which a Vehicle lacks, so it takes a
// Connector (connector.hpp): straight lines for a holonomic robot, Dubins
// paths for a car that only drives forward, or another connector. The Vehicle gives
// the sampling, the metric of the nearest-neighbour search and the collision
// check (SetStateFromCfg, IsStateValid). The result is a path of
// configurations, not a simulated trajectory: the dynamics are those of the
// connector.
//
// Each iteration shows in the viewer (debug_draw.hpp): the sample, the
// extension, the neighbourhood whose vertices may become the parent or be
// rewired, and a note of what happened. Standard library and glog.

#include "le_planners/algo/anytime.hpp"
#include "le_planners/algo/connector.hpp"
#include "le_planners/algo/debug_draw.hpp"
#include "le_planners/algo/nearest_neighbors.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct RrtStarOptions
    {
        double max_step  = 5;     ///< longest new edge (connector length)
        double goal_bias = 0.05;  ///< share of samples at the goal
        /// k = rewire_factor * k_RRG * log(n), k_RRG = e (1 + 1/dimension).
        /// 1 is the smallest k with the optimality guarantee. 0 turns
        /// choose-parent and rewiring off: then it is a plain RRT.
        double rewire_factor = 1.0;
        int    dimension     = 3;     ///< of the sampled space: (x, y, theta)
        double check_step    = 0.25;  ///< collision checks along an edge at most this far apart
        double output_step   = 0.5;   ///< spacing of the configurations of Solution()
        bool   stop_at_first_solution = false;
        NearestNeighborsOptions nn{};
    };

    template <Vehicle V, Connector C>
    class RrtStar
    {
    public:
        RrtStar(V& vehicle, C connector, Disc goal, RrtStarOptions opt = {})
            : vehicle_(vehicle), connector_(std::move(connector)), goal_(goal), opt_(opt), nn_(opt.nn)
        {
        }

        /// Adds the root from the vehicle's current configuration. Returns false if invalid.
        bool Initialize()
        {
            const Cfg root = vehicle_.GetCfg();
            vehicle_.SetStateFromCfg(root);
            if(!vehicle_.IsStateValid())
                return false;
            AddVertex(root, kNone, 0);
            return true;
        }

        /// Runs until the termination condition, or until the first solution
        /// with stop_at_first_solution. Returns kSolved if it found a solution.
        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0 && !Initialize())
            {
                LOG(ERROR) << "rrt_star: the start state is in collision";
                return PlanStatus::kInvalidStart;
            }
            debug::Layers({"sample", "new vertex", "extension", "neighbourhood", "neighbours", "goal sample", "blocked"});
            TerminationClock clock(term);
            clock_ = &clock;
            while(!(opt_.stop_at_first_solution && Solved()) && !clock.Tick())
                Iterate(rng);
            clock_ = nullptr;
            if(Solved())
                LOG(INFO) << "rrt_star: best cost " << BestCost() << " after " << iteration_ << " iterations ("
                          << trace_.Points().size() << " improvements, the first at iteration "
                          << trace_.Points().front().iteration << "): " << tree_.Size() << " vertices, " << rewired_
                          << " rewired";
            else
                LOG(INFO) << "rrt_star: not solved after " << iteration_ << " iterations: " << tree_.Size() << " vertices";
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        /// One sample: extend the nearest vertex towards it, choose the best
        /// parent among the k nearest, then rewire them through the new vertex.
        void Iterate(Rng& rng)
        {
            ++iteration_;
            const bool show   = debug::Enabled();
            Cfg        target = vehicle_.SampleCfg(rng);
            const bool goal   = UniformReal(rng) < opt_.goal_bias;
            if(goal)
            {
                target[0] = goal_.x;
                target[1] = goal_.y;
            }
            debug::Point(goal ? "goal sample" : "sample", XY(target));
            const int  nearest = nn_.Nearest([&](const int k) { return vehicle_.DistanceCfg(target, tree_[k].cfg); });
            const auto towards = connector_.Connect(tree_[nearest].cfg, target);
            const double len   = towards.Length();
            if(!std::isfinite(len) || len < kEpsilon)
            {
                if(show)
                    debug::Note("Nearest vertex " + std::to_string(nearest) + " cannot reach the sample: nothing added.");
                return;
            }
            const Cfg  x_new = len > opt_.max_step ? towards.At(opt_.max_step) : target;
            const auto edge  = connector_.Connect(tree_[nearest].cfg, x_new);
            if(!PathFree(edge))
            {
                if(show)
                {
                    DrawPath("blocked", edge);
                    debug::Note("Extension from vertex " + std::to_string(nearest) + " blocked: nothing added.");
                }
                return;
            }
            if(show)
                DrawPath("extension", edge);

            // Choose the parent: the cheapest of the k nearest that reaches x_new.
            int    parent    = nearest;
            double edge_cost = edge.Length();
            std::vector<int> near;
            if(opt_.rewire_factor > 0)
            {
                near = nn_.KNearest([&](const int k) { return vehicle_.DistanceCfg(x_new, tree_[k].cfg); }, NumNear());
                std::vector<std::pair<double, int>> by_cost;  // cost through q, q
                for(const int q : near)
                    if(q != nearest)
                        if(const double c = connector_.Connect(tree_[q].cfg, x_new).Length(); std::isfinite(c))
                            by_cost.emplace_back(tree_[q].g_cost + c, q);
                std::sort(by_cost.begin(), by_cost.end());
                for(const auto& [cost, q] : by_cost)
                {
                    if(cost >= tree_[parent].g_cost + edge_cost)
                        break;  // sorted: no cheaper one follows
                    const auto path = connector_.Connect(tree_[q].cfg, x_new);
                    if(PathFree(path))
                    {
                        parent    = q;
                        edge_cost = path.Length();
                        break;
                    }
                }
            }
            const int vid = AddVertex(x_new, parent, edge_cost);

            // Rewire: the near vertices that are cheaper to reach through x_new.
            int rewired = 0;
            for(const int q : near)
            {
                if(q == parent)
                    continue;
                const auto path = connector_.Connect(x_new, tree_[q].cfg);
                const double c  = tree_[vid].g_cost + path.Length();
                if(c < tree_[q].g_cost - kEpsilon && PathFree(path))
                {
                    Reparent(tree_, children_, q, vid, path.Length(), &observer);
                    ++rewired;
                }
            }
            rewired_ += rewired;
            if(PointDistance(XY(x_new), goal_.Center()) < goal_.radius)
                goal_vertices_.push_back(vid);
            const double best_before = BestCost();
            if(rewired > 0 || (!goal_vertices_.empty() && goal_vertices_.back() == vid))
                UpdateBest();
            if(show)
                Show(vid, nearest, parent, near, rewired, best_before);
        }

        [[nodiscard]] bool   Solved() const { return best_ != kNone; }
        [[nodiscard]] int    BestVertex() const { return best_; }
        [[nodiscard]] double BestCost() const { return Solved() ? tree_[best_].g_cost : kInfinity; }
        [[nodiscard]] long   Iterations() const { return iteration_; }
        [[nodiscard]] long   Rewired() const { return rewired_; }
        [[nodiscard]] const Tree&      GetTree() const { return tree_; }
        [[nodiscard]] const C&         GetConnector() const { return connector_; }
        [[nodiscard]] const CostTrace& Trace() const { return trace_; }

        /// The best path, with a configuration every output_step along each
        /// edge (the vehicle gives the state of each). Empty if not solved.
        [[nodiscard]] Trajectory Solution()
        {
            Trajectory t;
            if(!Solved())
                return t;
            const auto add = [&](const Cfg& c)
            {
                vehicle_.SetStateFromCfg(c);
                t.states.push_back(vehicle_.GetState());
                t.cfgs.push_back(c);
            };
            const std::vector<int> ids = tree_.PathTo(best_);
            add(tree_[ids.front()].cfg);
            for(std::size_t i = 1; i < ids.size(); ++i)
            {
                const auto   path = connector_.Connect(tree_[ids[i - 1]].cfg, tree_[ids[i]].cfg);
                const double len  = path.Length();
                const int    n    = std::max(1, static_cast<int>(std::ceil(len / opt_.output_step)));
                for(int k = 1; k < n; ++k)
                    add(path.At(len * k / n));
                add(tree_[ids[i]].cfg);
            }
            return t;
        }

        TreeObserver observer;

    private:
        /// k of the k-nearest: rewire_factor * e (1 + 1/d) * log(n), at least 1.
        [[nodiscard]] std::size_t NumNear() const
        {
            const double k_rrg = std::numbers::e * (1.0 + 1.0 / opt_.dimension);
            const double n     = static_cast<double>(tree_.Size());
            return static_cast<std::size_t>(std::max(1.0, std::ceil(opt_.rewire_factor * k_rrg * std::log(n))));
        }

        /// True if the robot is valid all along `path` (its start is not checked:
        /// it is a vertex already).
        template <typename Path>
        [[nodiscard]] bool PathFree(const Path& path)
        {
            const double len = path.Length();
            const int    n   = std::max(1, static_cast<int>(std::ceil(len / opt_.check_step)));
            for(int k = 1; k <= n; ++k)
            {
                vehicle_.SetStateFromCfg(path.At(len * k / n));
                if(!vehicle_.IsStateValid())
                    return false;
            }
            return true;
        }

        int AddVertex(const Cfg& cfg, const int parent, const double edge_cost)
        {
            vehicle_.SetStateFromCfg(cfg);
            TreeVertex v;
            v.state  = vehicle_.GetState();
            v.cfg    = cfg;
            v.parent = parent;
            v.time   = parent >= 0 ? tree_[parent].time + 1 : 0;
            v.g_cost = parent >= 0 ? tree_[parent].g_cost + edge_cost : 0;
            tree_.vertices.push_back(std::move(v));
            const int vid = tree_.Size() - 1;
            children_.Add(parent, vid);
            nn_.Add(vid, [this](const int a, const int b) { return vehicle_.DistanceCfg(tree_[a].cfg, tree_[b].cfg); });
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        /// The cheapest goal vertex; records it in the trace when it improves.
        void UpdateBest()
        {
            for(const int g : goal_vertices_)
                if(best_ == kNone || tree_[g].g_cost < tree_[best_].g_cost)
                    best_ = g;
            const double seconds = clock_ ? clock_->ElapsedSeconds() : 0;
            if(trace_.Improve(seconds, iteration_, BestCost()) && observer.on_solution_improved)
                observer.on_solution_improved(tree_, best_, BestCost());
        }

        /// Draws `path` (a connector's) as a polyline on `layer`: points along
        /// it, without those on a straight stretch.
        template <typename Path>
        void DrawPath(const std::string_view layer, const Path& path) const
        {
            const double        len = path.Length();
            const int           n   = std::clamp(static_cast<int>(std::ceil(len / opt_.check_step)), 1, 32);
            std::vector<Point2> pts{XY(path.At(0))};
            for(int k = 1; k <= n; ++k)
            {
                const Point2 p = XY(path.At(len * k / n));
                if(pts.size() >= 2)
                {
                    const Point2& a = pts[pts.size() - 2];
                    const Point2& b = pts.back();
                    if(std::abs((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])) < 1e-9 * (1 + len * len))
                        pts.back() = p;  // b is on the line from a to p
                    else
                        pts.push_back(p);
                }
                else
                    pts.push_back(p);
            }
            debug::Path(layer, pts);
        }

        /// What an iteration that added vertex `vid` did, for the viewer.
        void Show(const int vid, const int nearest, const int parent, const std::vector<int>& near, const int rewired,
                  const double best_before) const
        {
            const Point2 at = XY(tree_[vid].cfg);
            debug::Point("new vertex", at);
            if(!near.empty())
            {
                std::vector<Point2> pts;
                double              radius = 0;
                for(const int q : near)
                {
                    pts.push_back(XY(tree_[q].cfg));
                    radius = std::max(radius, PointDistance(at, pts.back()));
                }
                debug::Circle("neighbourhood", at, radius);
                debug::Points("neighbours", pts);
            }
            std::ostringstream note;
            note.precision(4);
            note << "New vertex " << vid << ", " << (parent == nearest ? "from the nearest vertex" : "not from the nearest vertex")
                 << ": its parent " << parent;
            if(near.size() > 1)
                note << " is the cheapest way in among its " << near.size() << " neighbours";
            note << ".";
            if(rewired > 0)
                note << " " << rewired << (rewired == 1 ? " neighbour is" : " neighbours are") << " cheaper through it: rewired.";
            if(BestCost() < best_before)
                note << (std::isfinite(best_before) ? " Better solution: cost " : " First solution: cost ") << BestCost() << ".";
            debug::Note(note.str());
            debug::Value("cost to come", tree_[vid].g_cost);
            debug::Value("neighbours (k)", static_cast<long>(near.size()));
            debug::Value("rewired", rewired);
            if(BestCost() < best_before)
                debug::Context("best cost", BestCost());
        }

        V&                      vehicle_;
        C                       connector_;
        Disc                    goal_;
        RrtStarOptions          opt_;
        Tree                    tree_;
        TreeChildren            children_;
        NearestNeighbors        nn_;
        std::vector<int>        goal_vertices_;
        int                     best_      = kNone;
        long                    iteration_ = 0;
        long                    rewired_   = 0;
        CostTrace               trace_;
        const TerminationClock* clock_ = nullptr;
    };
}
