#pragma once
// Prioritised planning, a baseline in [ICAPS17] and [JAIR18]
// (docs/papers/README.md): robots are planned one at
// a time in random order with the region-guided tree, against a reservation
// table of the robots planned before. Standard library only.

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/region_guided_tree.hpp"
#include "le_planners/algo/reservation.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/team.hpp"

#include <algorithm>
#include <functional>
#include <memory>
#include <vector>

namespace le_planners::algo
{
    struct PriorityOptions
    {
        RegionGuidedOptions tree{
            .extend      = {.min_steps = 20, .max_steps = 100, .prob_steer = 1.0, .reach_tol = 1.0},
            .sample_tol  = 5,
            .goal_factor = 1.1,
        };
        double reserve_clearance = 4;  // the RRT variant uses 5
        double goal_clearance    = 5;
    };

    template <Vehicle V>
    class PriorityPlanner
    {
    public:
        Metrics* metrics = nullptr;
        /// The viewer's hooks for robot r's tree, asked for when its tree starts.
        std::function<TreeObserver(int robot)> observer_for;

        PriorityPlanner(std::vector<RobotAgent<V>>& agents, const Roadmap& roadmap, PriorityOptions opt = {})
            : agents_(agents), roadmap_(roadmap), opt_(opt), paths_(agents.size()), reserved_(agents.size())
        {
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            TerminationClock clock(term);
            while(!Solved() && !clock.Done())
            {
                if(current_ == kNone)
                {
                    current_ = NextRobot(rng);
                    auto& a  = agents_[static_cast<std::size_t>(current_)];
                    const int goal_region = roadmap_.Locate(a.Goal().Center());
                    tree_ = std::make_unique<RegionGuidedTree<V>>(a.GetVehicle(), roadmap_,
                                                                  roadmap_.GoalIndexOfRegion(goal_region), a.Goal(),
                                                                  opt_.tree);
                    auto& veh           = a.GetVehicle();
                    tree_->extra_valid  = [this, &veh](const Tree&, int, const int time)
                    {
                        return detail::ClearOfReserved(XY(veh.GetCfg()), time, reserved_, current_,
                                                       opt_.reserve_clearance);
                    };
                    tree_->accept_solution = [this](const Tree& t, const int vid)
                    {
                        return detail::EndClearOfReserved(detail::XYs(ExtractTrajectory(t, vid)), reserved_, current_,
                                                          opt_.goal_clearance);
                    };
                    if(observer_for)
                        tree_->observer = observer_for(current_);
                    if(!tree_->Initialize())
                        return PlanStatus::kInvalidStart;
                }
                Termination one{.max_iterations = 1};
                const auto  st = tree_->Run(one, rng);
                (void)clock.Tick();
                if(st == PlanStatus::kFailed)
                    return st;
                if(tree_->Solved())
                {
                    paths_[static_cast<std::size_t>(current_)]    = tree_->Solution();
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
        [[nodiscard]] const RegionGuidedTree<V>* CurrentTree() const { return tree_.get(); }

    private:
        int NextRobot(Rng& rng)
        {
            std::vector<int> ids;
            for(int r = 0; r < static_cast<int>(paths_.size()); ++r)
                if(paths_[static_cast<std::size_t>(r)].Empty())
                    ids.push_back(r);
            Permute(rng, ids);
            return ids.front();  // non-empty: Run() only calls this while unsolved
        }

        std::vector<RobotAgent<V>>&           agents_;
        const Roadmap&                        roadmap_;
        PriorityOptions                       opt_;
        std::vector<Trajectory>               paths_;
        ReservationTable                      reserved_;
        int                                   current_ = kNone;
        std::unique_ptr<RegionGuidedTree<V>>  tree_;
    };
}
