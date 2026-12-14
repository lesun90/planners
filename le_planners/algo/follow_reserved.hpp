#pragma once
// Waypoint following for one robot of a team:
// avoids the other robots' time-indexed reserved positions and must stop
// at the last waypoint. Used by the coordinated planner. Standard library only.

#include "le_planners/algo/geometry2d.hpp"
#include "le_planners/algo/random.hpp"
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
    struct FollowWaypoint
    {
        Point2 center{};
        double radius    = 8;  // tube radius
        double reach_tol = 3;  // "reached" tolerance
    };

    /// The viewer's hooks into one FollowReserved tree.
    struct FollowReservedHooks
    {
        TreeObserver          observer;      ///< each new vertex
        std::function<void()> on_iteration;  ///< before each extension
    };

    /// Time-indexed planar positions of the other robots:
    /// reserved[r][t] = position of robot r at step t (last entry held afterwards).
    using ReservationTable = std::vector<std::vector<Point2>>;

    struct FollowReservedOptions
    {
        double weight_base        = 100000000.0;
        double select_penalty     = 0.1;
        int    extend_min_steps   = 40;
        int    extend_max_steps   = 80;
        double reach_target_tol   = 1.0;
        int    min_iterations     = 500;   // max iterations drawn uniformly in [min, min + 50]
        double robot_clearance    = 2.5;   // distance to reserved positions along the way
        double goal_clearance     = 5;     // distance to reserved positions after reaching the goal
        double stopped_speed      = 0.1;   // must be (almost) stopped at the goal
        double goal_tol_factor    = 1.5;   // goal reached within factor * last.reach_tol
    };

    struct FollowReservedResult
    {
        bool       solved_to_goal = false;  // reached the last waypoint without conflicts
        bool       has_valid_path = false;  // a usable (possibly partial) path exists
        Trajectory trajectory;
        std::vector<int> times;             // time index of every trajectory point
    };

    template <Vehicle V>
    class FollowReserved
    {
    public:
        struct Group
        {
            double           weight     = 0;
            double           dist2start = 0;
            std::vector<int> vids;
        };
        Metrics*            metrics = nullptr;
        FollowReservedHooks hooks;

        FollowReserved(V& vehicle, std::vector<FollowWaypoint> waypoints, ReservationTable reserved, const int self,
                       Rng& rng, FollowReservedOptions opt = {})
            : vehicle_(vehicle), wpts_(std::move(waypoints)), reserved_(std::move(reserved)), self_(self), opt_(opt)
        {
            max_iters_ = static_cast<int>(UniformInt(rng, opt_.min_iterations, opt_.min_iterations + 50));
        }

        /// Runs until solved or the iteration budget
        /// is exhausted, then extracts the best (possibly partial) path.
        FollowReservedResult Run(Rng& rng)
        {
            iters_  = 0;
            solved_ = kNone;
            if(tree_.Size() == 0)
            {
                if(!vehicle_.IsStateValid() || AddVertex(kNone) == kNone)
                    return {};
            }
            while(!Done())
            {
                Group* g = SelectGroup();
                if(!g)
                    break;
                const int    gid    = GroupKey(g);
                const Point2 target = SelectTarget(gid, rng);
                const int    vid    = SelectVertex(*g, target, rng);
                if(hooks.on_iteration)
                    hooks.on_iteration();
                Extend(vid, target, rng);
                ++iters_;
                g->weight *= opt_.select_penalty;
                if(g->weight < kEpsilon)
                    for(auto& [k, other] : groups_)
                        other.weight /= opt_.select_penalty;
            }
            return Extract(rng);
        }

    private:
        [[nodiscard]] int  N() const { return static_cast<int>(wpts_.size()); }
        [[nodiscard]] bool Done() const { return iters_ >= max_iters_ || solved_ >= 0; }

        int GroupKey(const Group* g) const
        {
            for(const auto& [k, other] : groups_)
                if(&other == g)
                    return k;
            return 0;
        }
        [[nodiscard]] double Weight(const int i) const
        {
            return N() <= 1 ? 1.0 : std::pow(opt_.weight_base, static_cast<double>(i) / (N() - 1));
        }
        [[nodiscard]] double DistFromStart(const int k) const
        {
            double d = 0;
            for(int i = 0; i < k; ++i)
                d += PointDistance(wpts_[static_cast<std::size_t>(i)].center, wpts_[static_cast<std::size_t>(i + 1)].center);
            return d;
        }
        [[nodiscard]] bool IsReachedWaypt(const Point2& p, const int k) const
        {
            return PointDistance(p, wpts_[static_cast<std::size_t>(k)].center) < wpts_[static_cast<std::size_t>(k)].reach_tol;
        }
        [[nodiscard]] bool IsReachedGoal(const Point2& p) const
        {
            return PointDistance(p, wpts_.back().center) < wpts_.back().reach_tol * opt_.goal_tol_factor;
        }
        [[nodiscard]] bool IsInside(const int w1, const int w2, const Point2& p) const
        {
            const auto& a = wpts_[static_cast<std::size_t>(w1)];
            const auto& b = wpts_[static_cast<std::size_t>(w2)];
            // Note: compares against radius(w1) * radius(w2).
            return PointSegmentDistanceSquared(p, a.center, b.center) <= a.radius * b.radius;
        }
        [[nodiscard]] bool CheckReserved(const Point2& p, const int time) const
        {
            for(int r = 0; r < static_cast<int>(reserved_.size()); ++r)
            {
                const auto& traj = reserved_[static_cast<std::size_t>(r)];
                if(r == self_ || traj.empty())
                    continue;
                const int id = std::min(time, static_cast<int>(traj.size()) - 1);
                if(PointDistance(p, traj[static_cast<std::size_t>(id)]) < opt_.robot_clearance)
                    return false;
            }
            return true;
        }
        [[nodiscard]] bool CheckSolvedReserved(const Point2& p, const int time) const
        {
            for(int r = 0; r < static_cast<int>(reserved_.size()); ++r)
            {
                if(r == self_)
                    continue;
                const auto& traj = reserved_[static_cast<std::size_t>(r)];
                for(int i = time; i < static_cast<int>(traj.size()); ++i)
                    if(PointDistance(p, traj[static_cast<std::size_t>(i)]) < opt_.goal_clearance)
                        return false;
            }
            return true;
        }

        Group* SelectGroup()
        {
            Group* best  = nullptr;
            double wbest = -kInfinity;
            for(auto& [k, g] : groups_)
                if(g.weight > wbest)
                {
                    wbest = g.weight;
                    best  = &g;
                }
            return best;
        }

        Point2 SelectTarget(const int id, Rng& rng)
        {
            const auto&  w    = wpts_[static_cast<std::size_t>(id)];
            const int    last = id >= 1 ? id - 1 : 0;
            const Point2 lw   = wpts_[static_cast<std::size_t>(last)].center;
            if(UniformReal(rng) < 0.1)
                return XY(vehicle_.SampleCfg(rng));
            if(id == N() - 1)
                return UniformReal(rng) < 0.8 ? SamplePointInCircle(rng, w.center[0], w.center[1], w.reach_tol)
                                              : SamplePointInCircle(rng, w.center[0], w.center[1], w.radius);
            auto sample = [&]
            {
                return UniformReal(rng) < 0.1 ? SamplePointInCircle(rng, w.center[0], w.center[1], w.reach_tol)
                                              : SamplePointInCircle(rng, w.center[0], w.center[1], w.radius);
            };
            if(last == 0 || PointDistance(w.center, lw) < 1.0)
                return sample();
            Point2 t = SamplePointInCircle(rng, w.center[0], w.center[1], w.radius);
            for(int i = 0; i < 40 && PointDistance(t, lw) < w.radius; ++i)
                t = sample();
            return t;
        }

        int SelectVertex(const Group& g, const Point2& target, Rng& rng) const
        {
            if(UniformReal(rng) < 0.5)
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
            const int nr_steps = static_cast<int>(UniformInt(rng, opt_.extend_min_steps, opt_.extend_max_steps));
            int       parent   = vid;
            vehicle_.SetState(tree_[vid].state);
            if(next_[static_cast<std::size_t>(parent)] == N() - 1)
                vehicle_.StartSteerToStop(rng);
            else
                vehicle_.StartSteerToPosition(rng);
            for(int i = 0; i < nr_steps && solved_ < 0; ++i)
            {
                if(next_[static_cast<std::size_t>(parent)] == N() - 1)
                    vehicle_.SteerToStop(target, rng);
                else
                    vehicle_.SteerToPosition(target, rng);
                vehicle_.SimulateOneStep(rng);
                {
                    ScopedTimer t(metrics, "ValidateCheckTime");
                    if(!vehicle_.IsStateValid())
                    {
                        if(metrics)
                            metrics->Add("CollisionWithObstacle", 1);
                        return;
                    }
                }
                const int vnew = AddVertex(parent);
                if(vnew == kNone)
                    return;
                if(HasReachedPosition(vehicle_, target, opt_.reach_target_tol))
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
            int next   = parent >= 0 ? next_[static_cast<std::size_t>(parent)] : 0;
            const auto p = XY(v.cfg);
            {
                ScopedTimer t(metrics, "ValidateCheckTime");
                if(!CheckReserved(p, v.time))
                {
                    if(metrics)
                        metrics->Add("CollisionWithRobots", 1);
                    return kNone;
                }
            }
            const int last = std::max(next - 1, 0);
            if(IsReachedWaypt(p, next))
            {
                if(next < N() - 1)
                    ++next;
            }
            else if(!IsInside(next, last, p))
                return kNone;

            const int time = v.time;
            tree_.vertices.push_back(std::move(v));
            next_.push_back(next);
            const int vid = tree_.Size() - 1;
            auto      it  = groups_.find(next);
            if(it == groups_.end())
                it = groups_.emplace(next, Group{Weight(next), DistFromStart(next), {}}).first;
            it->second.vids.push_back(vid);

            if(IsReachedGoal(p) && vehicle_.GetSpeed() < opt_.stopped_speed && CheckSolvedReserved(p, time) &&
               next == N() - 1)
                solved_ = vid;
            if(hooks.observer.on_vertex_added)
                hooks.observer.on_vertex_added(tree_, vid);
            return vid;
        }

        FollowReservedResult Extract(Rng& rng)
        {
            FollowReservedResult res;
            res.has_valid_path = true;
            int vid            = solved_;
            if(vid < 0)
            {
                // best partial path: random vertex of the group furthest along the waypoints
                Group* best  = nullptr;
                double dbest = -kInfinity;
                for(auto& [k, g] : groups_)
                    if(g.dist2start > dbest)
                    {
                        dbest = g.dist2start;
                        best  = &g;
                    }
                if(!best || best->vids.empty())
                {
                    res.has_valid_path = false;
                    return res;
                }
                vid = best->vids[static_cast<std::size_t>(UniformInt(rng, 0, static_cast<long>(best->vids.size()) - 1))];
                if(tree_[vid].parent <= 0)
                    res.has_valid_path = false;
            }
            else
                res.solved_to_goal = true;
            res.trajectory = ExtractTrajectory(tree_, vid);
            for(const int i : tree_.PathTo(vid))
                res.times.push_back(tree_[i].time);
            return res;
        }

        V&                          vehicle_;
        std::vector<FollowWaypoint> wpts_;
        ReservationTable            reserved_;
        int                         self_;
        FollowReservedOptions       opt_;
        Tree                        tree_;
        std::vector<int>            next_;
        std::map<int, Group>        groups_;
        int                         solved_    = kNone;
        int                         iters_     = 0;
        int                         max_iters_ = 500;
    };
}
