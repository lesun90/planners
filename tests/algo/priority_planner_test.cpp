// Example: prioritised planning with the region-guided tree.
#include "le_planners/algo/priority_planner.hpp"
#include "team_fixture.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(PriorityPlanner, SolvesTwoRobots)
    {
        TeamFixture     f;
        PriorityOptions opt;
        opt.tree.extend = {.min_steps = 5, .max_steps = 20, .prob_steer = 1.0, .reach_tol = 0.5};
        opt.tree.sample_tol = 1.0;
        PriorityPlanner<PointRobot> planner(f.agents, f.rm, opt);

        Rng        rng(32);
        const auto status = planner.Run(kTeamBudget, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);
        EXPECT_TRUE(f.AtGoals(planner.Solution()));
    }
}
