// Example: building a Roadmap from your own discrete abstraction.
//
// Fill `regions` (centre, neighbours, edge distances and weights), provide
// point location and in-region sampling, then call ComputeGoalData() with the
// goal regions. Every guided planner reads the per-goal costs and paths.
#include "fixtures.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(Roadmap, GoalDataIsShortestPathToEachGoal)
    {
        // 3 x 3 lattice, spacing 1, regions 0..8 (id = i + 3 j).
        Roadmap rm = MakeLattice(3, 3, 1.0, {0, 0});
        rm.ComputeGoalData({8});  // one goal: the top-right corner

        EXPECT_EQ(rm.NumGoals(), 1);
        EXPECT_EQ(rm.GoalIndexOfRegion(8), 0);
        EXPECT_EQ(rm.GoalIndexOfRegion(0), kNone);
        EXPECT_DOUBLE_EQ(rm.DistToGoal(0, 0), 4.0);
        EXPECT_DOUBLE_EQ(rm.MaxDistToGoal(0), 4.0);
        EXPECT_DOUBLE_EQ(rm.MinDistToGoal(0), 0.0);
        const auto& path = rm.PathToGoal(0, 0);  // region 0 -> ... -> goal
        EXPECT_EQ(path.front(), 0);
        EXPECT_EQ(path.back(), 8);
        EXPECT_EQ(path.size(), 5u);
    }

    TEST(Roadmap, LocateAndSample)
    {
        Roadmap rm = MakeLattice(3, 3, 2.0, {0, 0});
        EXPECT_EQ(rm.Locate({2.1, 3.9}), 1 + 3 * 2);
        Rng rng(1);
        const Point2 p = rm.sample_in_region(4, 0.0, rng);
        EXPECT_LE(PointDistance(p, rm.regions[4].center), 0.6 + 1e-9);
    }

    TEST(Roadmap, EdgesCompatibleDetectsSwapsAndSharedTargets)
    {
        Roadmap rm = MakeLattice(5, 1, 10.0, {0, 0});  // a corridor 0-1-2-3-4
        rm.min_clearance = 4;
        EXPECT_FALSE(rm.EdgesCompatible(1, 2, 2, 1));  // head-on swap
        EXPECT_FALSE(rm.EdgesCompatible(1, 2, 3, 2));  // same target region
        EXPECT_TRUE(rm.EdgesCompatible(0, 1, 3, 4));   // far apart
    }
}
