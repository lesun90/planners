// Example: the nearest-neighbour index used by the planners. Pick the backend
// (GNAT by default, or a linear scan); the answers are identical.
#include "le_planners/algo/nearest_neighbors.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace le_planners::algo
{
    TEST(NearestNeighbors, CallerSuppliesTheMetric)
    {
        const std::vector<Point2> pts{{0, 0}, {5, 5}, {1, 0}};
        auto pair_dist = [&](const int a, const int b) { return PointDistance(pts[static_cast<std::size_t>(a)], pts[static_cast<std::size_t>(b)]); };
        const Point2 q{0.9, 0.1};
        auto         dist = [&](const int k) { return PointDistance(pts[static_cast<std::size_t>(k)], q); };

        for(const NnBackend backend : {NnBackend::kGnat, NnBackend::kLinear})
        {
            NearestNeighbors nn({.backend = backend});
            for(int i = 0; i < 3; ++i)
                nn.Add(i, pair_dist);
            EXPECT_EQ(nn.Nearest(dist), 2);
            EXPECT_EQ(nn.KNearest(dist, 2), (std::vector<int>{2, 0}));
            EXPECT_EQ(nn.Nearest(dist, /*exclude=*/2), 0);
        }
    }

    TEST(NearestNeighbors, TiesGoToTheSmallestKey)
    {
        const std::vector<Point2> pts{{1, 0}, {-1, 0}, {0, 1}};
        auto pair_dist = [&](const int a, const int b) { return PointDistance(pts[static_cast<std::size_t>(a)], pts[static_cast<std::size_t>(b)]); };
        auto dist      = [&](const int k) { return PointDistance(pts[static_cast<std::size_t>(k)], Point2{0, 0}); };
        for(const NnBackend backend : {NnBackend::kGnat, NnBackend::kLinear})
        {
            NearestNeighbors nn({.backend = backend});
            for(const int i : {2, 0, 1})  // insertion order does not matter
                nn.Add(i, pair_dist);
            EXPECT_EQ(nn.Nearest(dist), 0);
            EXPECT_EQ(nn.KNearest(dist, 3), (std::vector<int>{0, 1, 2}));
        }
    }
}
