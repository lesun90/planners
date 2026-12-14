#pragma once
// Per-robot target generation along a roadmap route, shared by the team
// planners: each robot steers towards samples in the next regions of its
// route (Section 4 of [JAIR18]; docs/papers/README.md). Standard library only.

#include "le_planners/algo/follow_reserved.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/roadmap.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/types.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct AgentOptions
    {
        double tol_reach     = 3;
        double sample_radius = 8;
        double goal_factor   = 1.1;  // HasReachGoal: distance < factor * goal radius
    };

    /// Steering state of one robot of a team. Holds a non-owning pointer to the
    /// vehicle and the roadmap.
    template <Vehicle V>
    class RobotAgent
    {
    public:
        RobotAgent(V& vehicle, const Roadmap& roadmap, const int id, const Disc goal, AgentOptions opt = {})
            : vehicle_(&vehicle), roadmap_(&roadmap), id_(id), goal_(goal), opt_(opt)
        {
            goal_region_ = roadmap.Locate(goal.Center());
        }

        [[nodiscard]] V&             GetVehicle() { return *vehicle_; }
        [[nodiscard]] const V&       GetVehicle() const { return *vehicle_; }
        [[nodiscard]] int            Id() const { return id_; }
        [[nodiscard]] const Disc&    Goal() const { return goal_; }
        [[nodiscard]] Point2         Target() const { return XY(target_); }
        /// Full target configuration (heading kept from the last random sample).
        [[nodiscard]] const Cfg&     TargetCfg() const { return target_; }
        [[nodiscard]] const AgentOptions& Options() const { return opt_; }

        [[nodiscard]] int CurrentRegion() const { return roadmap_->Locate(XY(vehicle_->GetCfg())); }

        /// Last region of the current path, or the goal region when there is no
        /// path (the centralized planner).
        [[nodiscard]] int GoalRegion() const { return path_.empty() ? goal_region_ : path_.back(); }
        [[nodiscard]] Point2 GoalRegionCenter() const
        {
            const int g = GoalRegion();
            return g >= 0 ? roadmap_->regions[static_cast<std::size_t>(g)].center : goal_.Center();
        }

        [[nodiscard]] bool HasReachGoal() const
        {
            return PointDistance(goal_.Center(), XY(vehicle_->GetCfg())) < opt_.goal_factor * goal_.radius;
        }
        [[nodiscard]] bool HasReachTarget() const
        {
            return PointDistance(XY(vehicle_->GetCfg()), Target()) < opt_.tol_reach;
        }

        void SetPath(std::vector<int> path)
        {
            step_ = 0;
            path_ = std::move(path);
        }
        [[nodiscard]] const std::vector<int>& Path() const { return path_; }

        void SampleNextTargetAtGoal(Rng& rng)
        {
            const Point2 c = GoalRegionCenter();
            SetTargetXY(SamplePointInCircle(rng, c[0], c[1], opt_.tol_reach));
        }
        void SampleRandomTarget(Rng& rng) { target_ = vehicle_->SampleCfg(rng); }

        void SampleTargetInRegion(const int region, Rng& rng)
        {
            const Point2& w = roadmap_->regions[static_cast<std::size_t>(region)].center;
            if(UniformReal(rng) < 0.25)
                SetTargetXY(SamplePointInCircle(rng, w[0], w[1], opt_.tol_reach));
            else
                SetTargetXY(SamplePointInCircle(rng, w[0], w[1], opt_.sample_radius));
        }

        /// Next region along the path.
        void GenerateTarget(Rng& rng)
        {
            if(path_.empty())
            {
                SampleRandomTarget(rng);
                return;
            }
            const int step = 1;
            const int last = static_cast<int>(path_.size()) - 1;
            from_          = CurrentRegion();
            step_          = std::min(step_ + step, last);
            to_            = path_[static_cast<std::size_t>(step_)];
            SampleTargetInRegion(to_, rng);
            const int next = path_[static_cast<std::size_t>(std::min(step_ + 1, last))];
            // Note: the stop flags are never cleared, so once a
            // robot decides to stop it keeps steering-to-stop in later extensions.
            if(from_ == to_)
                should_stop_ = true;
            else if(next == to_)
                prepare_to_stop_ = true;
            if((prepare_to_stop_ || should_stop_) && to_ == GoalRegion())
                SampleNextTargetAtGoal(rng);
            if(!prepare_to_stop_ && !should_stop_ && UniformReal(rng) < 0.1)
                SampleRandomTarget(rng);
        }

        /// Random target anywhere (centralized planner).
        void GenerateRandomTarget(Rng& rng)
        {
            SampleRandomTarget(rng);
            if(UniformReal(rng) < 0.1)
            {
                prepare_to_stop_ = true;
                SampleNextTargetAtGoal(rng);
            }
        }

        void StartSteerToTarget(Rng& rng) { vehicle_->StartSteerToPosition(rng); }

        /// Steer one control step towards the target and simulate it.
        void SteerToTarget(Rng& rng)
        {
            if(prepare_to_stop_)
                vehicle_->SteerToStop(Target(), rng);
            else if(should_stop_ && to_ >= 0)
                vehicle_->SteerToStop(roadmap_->regions[static_cast<std::size_t>(to_)].center, rng);
            else
                vehicle_->SteerToPosition(Target(), rng);
            vehicle_->SimulateOneStep(rng);
        }

        /// Plan with FollowReserved
        /// along the current region path, starting from `start`.
        FollowReservedResult FollowRegionPath(const State& start, const ReservationTable& reserved, Rng& rng,
                                              Metrics* metrics, const FollowReservedOptions& fopt = {},
                                              FollowReservedHooks hooks = {})
        {
            vehicle_->SetState(start);
            std::vector<FollowWaypoint> wps;
            wps.push_back({XY(vehicle_->GetCfg()), opt_.sample_radius, opt_.tol_reach});
            for(std::size_t i = 1; i < path_.size(); ++i)
            {
                wps.push_back({roadmap_->regions[static_cast<std::size_t>(path_[i])].center, opt_.sample_radius,
                               opt_.tol_reach});
                if(path_[i] == path_[i - 1])
                {
                    path_.resize(i + 1);
                    break;
                }
            }
            wps.back().reach_tol = 2.5;
            FollowReserved<V> fp(*vehicle_, std::move(wps), reserved, id_, rng, fopt);
            fp.metrics = metrics;
            fp.hooks   = std::move(hooks);
            FollowReservedResult res;
            for(int i = 0; i < 5 && !res.has_valid_path; ++i)
                res = fp.Run(rng);
            return res;
        }

    private:
        void SetTargetXY(const Point2& p)
        {
            target_[0] = p[0];
            target_[1] = p[1];
        }

        V*             vehicle_;
        const Roadmap* roadmap_;
        int            id_;
        Disc           goal_;
        AgentOptions   opt_;
        int            goal_region_ = kNone;
        std::vector<int> path_;
        int            step_            = 0;
        int            from_            = kNone;
        int            to_              = kNone;
        Cfg            target_{};
        bool           should_stop_     = false;
        bool           prepare_to_stop_ = false;
    };
}
