// Example: prioritised planning with an RRT per robot.
#include "le_planners/algo/priority_rrt_planner.hpp"
#include "team_fixture.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(PriorityRrtPlanner, SolvesTwoRobots)
    {
        TeamFixture        f;
        PriorityRrtOptions opt;
        opt.extend = {.min_steps = 5, .max_steps = 20, .prob_steer = 1.0, .reach_tol = 1.0};
        PriorityRrtPlanner<PointRobot> planner(f.agents, opt);

        Rng        rng(33);
        const auto status = planner.Run(kTeamBudget, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);
        EXPECT_TRUE(f.AtGoals(planner.Solution()));
    }
}
