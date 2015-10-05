// Example: abstraction-guided expansion (the "E planner").
//
// Besides a vehicle and a goal, the planner needs a Roadmap with goal data:
// tree vertices are grouped by roadmap region and regions closer (in the
// roadmap) to the goal are expanded first.
#include "fixtures.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(RegionGuidedTree, FollowsTheRoadmapToTheGoal)
    {
        World world;
        world.obstacles = {{10, 10, 3}};

        // 5 x 5 lattice over the world; the region at the obstacle is invalid.
        Roadmap   rm          = MakeLattice(5, 5, 4.0, {2, 2}, &world);
        const int goal_region = rm.Locate({18, 18});
        rm.ComputeGoalData({goal_region});

        PointRobot robot(world, {2, 2});
        RegionGuidedTree<PointRobot> planner(
            robot, rm, rm.GoalIndexOfRegion(goal_region), Disc{18, 18, 1.0},
            RegionGuidedOptions{.extend = {.min_steps = 5, .max_steps = 20, .reach_tol = 0.5}, .sample_tol = 1.0});

        Rng        rng(3);
        const auto status = planner.Run(Termination{.max_iterations = 20000, .max_seconds = 30}, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);
        EXPECT_LT(PointDistance(XY(planner.Solution().cfgs.back()), {18, 18}), 1.0);
    }

    TEST(RegionGuidedTree, ExtraValidityHookCanRejectVertices)
    {
        World      world;
        Roadmap    rm = MakeLattice(5, 5, 4.0, {2, 2});
        rm.ComputeGoalData({rm.Locate({18, 18})});
        PointRobot robot(world, {2, 2});
        RegionGuidedTree<PointRobot> planner(robot, rm, 0, Disc{18, 18, 1.0});
        planner.extra_valid = [](const Tree&, int, int time) { return time < 3; };  // depth limit

        Rng rng(4);
        planner.Run({.max_iterations = 200}, rng);
        for(const auto& v : planner.GetTree().vertices)
            EXPECT_LT(v.time, 3);
    }
}
