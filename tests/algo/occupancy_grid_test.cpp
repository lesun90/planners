// The occupancy grid and its cost to go (le_planners/algo/occupancy_grid.hpp).
#include "le_planners/algo/occupancy_grid.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace le_planners::algo::testing
{
    TEST(OccupancyGrid, CellsAndCentres)
    {
        const OccupancyGrid g({-5, -2}, {5, 2}, 0.5);
        EXPECT_EQ(g.Nx(), 20);
        EXPECT_EQ(g.Ny(), 8);
        EXPECT_EQ(g.Cell({-5, -2}), 0);
        EXPECT_EQ(g.Cell({-6, 0}), kNone);
        const Point2 c = g.Center(g.Cell({1.1, 0.7}));
        EXPECT_DOUBLE_EQ(c[0], 1.25);
        EXPECT_DOUBLE_EQ(c[1], 0.75);
    }

    TEST(OccupancyGrid, CostToGoIsOctileInTheOpen)
    {
        const OccupancyGrid g({0, 0}, {10, 10}, 1.0);
        const auto          d = CostToGo(g, {0.5, 0.5});
        // From (3.5, 1.5): 1 diagonal step and 2 straight.
        EXPECT_NEAR(d[static_cast<std::size_t>(g.Cell({3.5, 1.5}))], std::numbers::sqrt2 + 2, 1e-12);
        EXPECT_DOUBLE_EQ(d[0], 0);
    }

    TEST(OccupancyGrid, WallsAndNoCornerCutting)
    {
        // A wall at x in [4, 5) with a gap at the top row.
        auto g = OccupancyGrid::Make({0, 0}, {10, 10}, 1.0,
                                     [](const Point2& c) { return c[0] > 4 && c[0] < 5 && c[1] < 9; });
        const auto d = CostToGo(g, {0.5, 0.5});
        const auto right = d[static_cast<std::size_t>(g.Cell({5.5, 0.5}))];
        EXPECT_GT(right, 16);  // up, over and down: not through the wall
        EXPECT_LT(right, kInfinity);
        EXPECT_EQ(d[static_cast<std::size_t>(g.Cell({4.5, 0.5}))], kInfinity);  // blocked
        // Closing the gap separates the two sides.
        g.SetBlocked(g.Cell({4.5, 9.5}), true);
        EXPECT_EQ(CostToGo(g, {0.5, 0.5})[static_cast<std::size_t>(g.Cell({5.5, 0.5}))], kInfinity);
    }
}
