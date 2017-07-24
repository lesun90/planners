// Example: decoupled coordination: discrete paths + per-robot waypoint
// following with a reservation table.
#include "le_planners/algo/coordinated_planner.hpp"
#include "team_fixture.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(CoordinatedPlanner, SolvesTwoRobots)
    {
        TeamFixture f;
        CoordinatedOptions opt;
        opt.follow.extend_min_steps = 10;
        opt.follow.extend_max_steps = 30;
        opt.follow.reach_target_tol = 0.05;  // the toy robot only stops when steered right onto the target
        CoordinatedPlanner<PointRobot> planner(f.agents, f.rm, f.CoopSearch(), opt);

        Rng        rng(31);
        const auto status = planner.Run(kTeamBudget, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);
        const auto sol = planner.Solution();
        EXPECT_TRUE(f.AtGoals(sol));
        EXPECT_EQ(sol.robots[0].cfgs.size(), sol.robots[1].cfgs.size());
    }
}
