// Example: one robot of a team following waypoints while avoiding the
// time-indexed trajectories already reserved by other robots.
#include "fixtures.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(FollowReserved, ReachesGoalAndStops)
    {
        World      world;
        PointRobot robot(world, {2, 10});
        Rng        rng(6);

        const std::vector<FollowWaypoint> wps{{{2, 10}, 3, 1}, {{10, 10}, 3, 1}, {{18, 10}, 3, 1}};
        // Robot 1 (the other robot) sits still far away at (10, 2).
        const ReservationTable reserved{{}, {{10, 2}}};

        FollowReserved<PointRobot> planner(robot, wps, reserved, /*self=*/0, rng,
                                           FollowReservedOptions{.extend_min_steps = 10, .extend_max_steps = 30, .reach_target_tol = 0.05});
        const auto res = planner.Run(rng);
        ASSERT_TRUE(res.has_valid_path);
        ASSERT_TRUE(res.solved_to_goal);
        EXPECT_LT(PointDistance(XY(res.trajectory.cfgs.back()), {18, 10}), 1.5);
        EXPECT_EQ(res.times.size(), res.trajectory.cfgs.size());
    }

    TEST(FollowReserved, NeverComesCloseToAReservedRobot)
    {
        World      world;
        PointRobot robot(world, {2, 10});
        Rng        rng(7);
        const std::vector<FollowWaypoint> wps{{{2, 10}, 3, 1}, {{18, 10}, 3, 1}};
        const ReservationTable reserved{{}, {{10, 10}}};  // parked in the middle of the corridor
        FollowReserved<PointRobot> planner(robot, wps, reserved, 0, rng);
        const auto res = planner.Run(rng);
        for(const auto& c : res.trajectory.cfgs)
            EXPECT_GE(PointDistance(XY(c), {10, 10}), 2.5);
    }
}
