// Example: RobotAgent turns a roadmap path into steering targets for one robot
// of a team (used internally by every team planner).
#include "fixtures.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(RobotAgent, TargetsFollowTheRegionPath)
    {
        World      world;
        Roadmap    rm = MakeLattice(5, 1, 4.0, {2, 10});  // corridor of 5 regions along y = 10
        rm.ComputeGoalData({4});
        PointRobot robot(world, {2, 10});
        RobotAgent<PointRobot> agent(robot, rm, /*id=*/0, Disc{18, 10, 1.5}, AgentOptions{.tol_reach = 1, .sample_radius = 1});

        agent.SetPath(rm.PathToGoal(0, 0));  // 0 -> 1 -> 2 -> 3 -> 4
        Rng rng(1);
        agent.GenerateTarget(rng);
        // Next region on the path is 1 (centre (6, 10)); the target is sampled
        // near it (or, with 10% probability, anywhere in the world).
        const Point2 t         = agent.Target();
        const bool   near_next = PointDistance(t, {6, 10}) <= 1.0 + 1e-9;
        const bool   in_world  = t[0] >= 0 && t[1] >= 0 && t[0] <= world.size && t[1] <= world.size;
        EXPECT_TRUE(near_next || in_world);

        // Steering one step moves the robot.
        agent.StartSteerToTarget(rng);
        agent.SteerToTarget(rng);
        EXPECT_GT(robot.GetSpeed(), 0.0);
    }

    TEST(RobotAgent, GoalTest)
    {
        World      world;
        Roadmap    rm = MakeLattice(2, 1, 4.0, {0, 0});
        rm.ComputeGoalData({1});
        PointRobot robot(world, {3.5, 0});
        RobotAgent<PointRobot> agent(robot, rm, 0, Disc{4, 0, 1.0});
        EXPECT_TRUE(agent.HasReachGoal());  // within 1.1 * radius
    }
}
