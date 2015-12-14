// Example: waypoint following inside tubes (waypoint-following paper).
//
// Give a list of waypoint discs; the first one must contain the start. The
// robot has to stay inside the tube of radius r_i around the segment
// (w_{i-1}, w_i) until it reaches waypoint i.
#include "fixtures.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(FollowTube, VisitsWaypointsInOrder)
    {
        World      world;  // empty 20 x 20
        PointRobot robot(world, {2, 2});
        const std::vector<Disc> waypoints{{2, 2, 1.5}, {10, 2, 1.5}, {10, 10, 1.5}, {18, 10, 1.5}};

        FollowTube<PointRobot> planner(robot, waypoints,
                                       FollowTubeOptions{.extend_min_steps = 5, .extend_max_steps = 20, .min_dist_one_step = 0.3});
        Rng        rng(5);
        const auto status = planner.Run(Termination{.max_iterations = 20000, .max_seconds = 30}, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);

        // Every state stays within the union of the tubes (plus the start disc).
        const auto sol = planner.Solution();
        for(const auto& c : sol.cfgs)
        {
            bool inside = PointDistance(XY(c), waypoints[0].Center()) <= waypoints[0].radius + 1e-9;
            for(std::size_t i = 1; i < waypoints.size() && !inside; ++i)
                inside = PointSegmentDistanceSquared(XY(c), waypoints[i - 1].Center(), waypoints[i].Center()) <=
                         waypoints[i].radius * waypoints[i].radius + 1e-9;
            EXPECT_TRUE(inside);
        }
        EXPECT_LE(PointDistance(XY(sol.cfgs.back()), waypoints.back().Center()), 1.0 + 1e-9);
    }
}
