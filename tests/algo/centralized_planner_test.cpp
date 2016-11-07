// Example: composite-space RRT for a team.
#include "le_planners/algo/centralized_planner.hpp"
#include "team_fixture.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(CentralizedPlanner, SolvesTwoRobots)
    {
        TeamFixture f;
        CentralizedPlanner<PointRobot> planner(f.agents, CentralizedOptions{.min_steps = 5, .max_steps = 30});
        Rng        rng(22);
        const auto status = planner.Run(kTeamBudget, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);
        EXPECT_TRUE(f.AtGoals(planner.Solution()));
    }
}
