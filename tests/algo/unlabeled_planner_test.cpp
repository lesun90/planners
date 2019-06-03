// Example: unlabelled planning - any robot may take any goal. The planner
// assigns goals with the Hungarian algorithm and is solved when every goal
// region is occupied.
#include "team_fixture.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(UnlabeledPlanner, CoversAllGoalRegions)
    {
        TeamFixture f;
        UnlabeledPlanner<PointRobot> planner(f.agents, f.rm, f.CoopSearch(), UnlabeledOptions{.min_steps = 5, .max_steps = 30});
        Rng        rng(41);
        const auto status = planner.Run(kTeamBudget, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);

        const auto sol = planner.Solution();
        std::vector<int> occupied;
        for(const auto& t : sol.robots)
            occupied.push_back(f.rm.Locate(XY(t.cfgs.back())));
        for(const int g : f.rm.GoalRegions())
            EXPECT_NE(std::find(occupied.begin(), occupied.end(), g), occupied.end());
    }
}
