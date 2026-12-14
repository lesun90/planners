#pragma once
// Prioritised planning with an RRT per robot, a baseline in [JAIR18]
// (docs/papers/README.md).
// Standard library only.

#include "le_planners/algo/nearest_neighbors.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/reservation.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/team.hpp"

#include <algorithm>
#include <functional>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct PriorityRrtOptions
    {
        ExtendParams extend{.min_steps = 20, .max_steps = 100, .prob_steer = 1.0, .reach_tol = 3.0};
        double       reserve_clearance = 5;
        double       goal_clearance    = 5;
        NearestNeighborsOptions nn{};
    };

    template <Vehicle V>
    class PriorityRrtPlanner
    {
    public:
        Metrics* metrics = nullptr;
        /// The viewer's hooks for robot r's tree, asked for when its tree starts.
        std::function<TreeObserver(int robot)> observer_for;

        PriorityRrtPlanner(std::vector<RobotAgent<V>>& agents, PriorityRrtOptions opt = {})
            : agents_(agents), opt_(opt), paths_(agents.size()), reserved_(agents.size()), nn_(opt.nn)
        {
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
            {
                if(current_ == kNone)
                {
                    std::vector<int> ids;
                    for(int r = 0; r < static_cast<int>(paths_.size()); ++r)
                        if(paths_[static_cast<std::size_t>(r)].Empty())
                            ids.push_back(r);
                    Permute(rng, ids);
                    current_ = ids.front();
                    tree_    = Tree{};
                    nn_.Clear();
                    solved_   = kNone;
                    observer_ = observer_for ? observer_for(current_) : TreeObserver{};
                    auto& v   = Agent().GetVehicle();
                    if(!v.IsStateValid())
                        return PlanStatus::kInvalidStart;
                    AddVertex(kNone);
                    Agent().SampleRandomTarget(rng);
                }
                Iterate(rng);
                if(solved_ != kNone)
                {
                    paths_[static_cast<std::size_t>(current_)]    = ExtractTrajectory(tree_, solved_);
                    reserved_[static_cast<std::size_t>(current_)] = detail::XYs(paths_[static_cast<std::size_t>(current_)]);
                    current_                                      = kNone;
                }
            }
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        [[nodiscard]] bool Solved() const
        {
            return std::ranges::all_of(paths_, [](const Trajectory& t) { return !t.Empty(); });
        }
        [[nodiscard]] TeamSolution Solution() const
        {
            TeamSolution sol{paths_};
            PadToSameLength(sol);
            return sol;
        }

    private:
        RobotAgent<V>& Agent() { return agents_[static_cast<std::size_t>(current_)]; }

        void Iterate(Rng& rng)
        {
            auto& a = Agent();
            auto& v = a.GetVehicle();
            a.SampleRandomTarget(rng);
            if(UniformReal(rng) < 0.1)
                a.SampleNextTargetAtGoal(rng);  // keeps the sampled heading
            const Cfg target = a.TargetCfg();
            const int vid = nn_.Nearest([&](const int k) { return v.DistanceCfg(target, tree_[k].cfg); });

            const bool steer    = UniformReal(rng) < opt_.extend.prob_steer;
            const int  nr_steps = static_cast<int>(UniformInt(rng, opt_.extend.min_steps, opt_.extend.max_steps));
            int        parent   = vid;
            v.SetState(tree_[vid].state);
            a.StartSteerToTarget(rng);
            for(int i = 0; i < nr_steps && solved_ == kNone; ++i)
            {
                a.SteerToTarget(rng);
                if(!v.IsStateValid())
                {
                    if(metrics)
                        metrics->Add("CollisionWithObstacle", 1);
                    return;
                }
                if(!detail::ClearOfReserved(XY(v.GetCfg()), tree_[parent].time + 1, reserved_, current_,
                                            opt_.reserve_clearance))
                {
                    if(metrics)
                        metrics->Add("CollisionWithRobots", 1);
                    return;
                }
                parent = AddVertex(parent);
                if(steer && a.HasReachTarget())
                    return;
            }
        }

        int AddVertex(const int parent)
        {
            auto&      a = Agent();
            TreeVertex tv;
            tv.state  = a.GetVehicle().GetState();
            tv.cfg    = a.GetVehicle().GetCfg();
            tv.parent = parent;
            tv.time   = parent >= 0 ? tree_[parent].time + 1 : 0;
            tree_.vertices.push_back(std::move(tv));
            const int vid = tree_.Size() - 1;
            auto& veh = a.GetVehicle();
            nn_.Add(vid, [this, &veh](const int x, const int y) { return veh.DistanceCfg(tree_[x].cfg, tree_[y].cfg); });
            if(observer_.on_vertex_added)
                observer_.on_vertex_added(tree_, vid);
            if(a.HasReachGoal() && detail::EndClearOfReserved(detail::XYs(ExtractTrajectory(tree_, vid)), reserved_,
                                                              current_, opt_.goal_clearance))
                solved_ = vid;
            return vid;
        }

        std::vector<RobotAgent<V>>& agents_;
        PriorityRrtOptions          opt_;
        std::vector<Trajectory>     paths_;
        ReservationTable            reserved_;
        int                         current_ = kNone;
        Tree                        tree_;
        TreeObserver                observer_;  ///< of the current robot's tree
        NearestNeighbors            nn_;
        int                         solved_ = kNone;
    };
}
