// Tests of {{Name}} (le_planners/algo/{{name}}.hpp), with the toy robot of
// fixtures.hpp: no scene, no framework. Made by `./le new planner {{name}}`.
//   ./le test //tests/algo:{{name}}_test
#include "fixtures.hpp"

#include "le_planners/algo/{{name}}.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST({{Name}}, ReachesGoalAroundObstacle)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        PointRobot           robot(world, /*start=*/{2, 2});
        {{Name}}<PointRobot> planner(robot, Disc{18, 18, 1.0},
                                     {.extend = {.min_steps = 5, .max_steps = 20, .reach_tol = 0.5}, .goal_bias = 0.1});
        Rng rng(1);
        ASSERT_EQ(planner.Run(Termination{.max_iterations = 20000}, rng), PlanStatus::kSolved);
        for(const auto& c : planner.Solution().cfgs)  // every state on the path is free
            EXPECT_TRUE(world.Free(XY(c), 0.1));
    }

    TEST({{Name}}, SameSeedSameTree)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        auto run = [&]
        {
            PointRobot           robot(world, {2, 2});
            {{Name}}<PointRobot> planner(robot, Disc{18, 18, 1.0});
            Rng                  rng(7);
            (void)planner.Run(Termination{.max_iterations = 2000}, rng);
            return planner.GetTree().Size();
        };
        EXPECT_EQ(run(), run());
    }
}
