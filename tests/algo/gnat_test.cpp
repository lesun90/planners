// Example: GNAT, an exact nearest-neighbour index for any metric space.
//
//   1. Add(key, pair_dist): you keep the data; the index stores int keys and
//      asks you for the distance between two stored keys.
//   2. Nearest(dist) / KNearest(dist, k): `dist(key)` is the distance from
//      your query to a stored key.
//
// The answers are exactly a linear scan's (ties go to the smallest key), so
// swapping the index never changes a planner's output, only its speed.
#include "le_planners/algo/gnat.hpp"
#include "le_planners/algo/nearest_neighbors.hpp"
#include "le_planners/algo/random.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace le_planners::algo
{
    TEST(Gnat, BasicUse)
    {
        std::vector<Point2> pts;
        Gnat                gnat;
        auto pair_dist = [&](const int a, const int b) { return PointDistance(pts[static_cast<std::size_t>(a)], pts[static_cast<std::size_t>(b)]); };
        for(int i = 0; i < 1000; ++i)
        {
            pts.push_back({static_cast<double>(i % 40), static_cast<double>(i / 40)});
            gnat.Add(i, pair_dist);
        }
        const Point2 q{10.2, 3.9};
        auto         dist = [&](const int k) { return PointDistance(pts[static_cast<std::size_t>(k)], q); };
        EXPECT_EQ(gnat.Nearest(dist), 4 * 40 + 10);  // the grid point (10, 4)
        EXPECT_EQ(gnat.KNearest(dist, 3).size(), 3u);
    }

    TEST(Gnat, SameAnswersAsLinearScan)
    {
        // Points on a coarse grid, so many distances tie exactly.
        Rng                 rng(5);
        std::vector<Point2> pts;
        Gnat                gnat(GnatOptions{.degree = 4, .min_degree = 2, .max_degree = 6, .max_leaf = 8});
        LinearScan          linear;
        auto pair_dist = [&](const int a, const int b) { return PointDistance(pts[static_cast<std::size_t>(a)], pts[static_cast<std::size_t>(b)]); };
        for(int i = 0; i < 3000; ++i)
        {
            pts.push_back({static_cast<double>(UniformInt(rng, 0, 30)), static_cast<double>(UniformInt(rng, 0, 30))});
            gnat.Add(i, pair_dist);
            linear.Add(i);
        }
        ASSERT_EQ(gnat.Size(), linear.Size());
        for(int t = 0; t < 500; ++t)
        {
            const Point2 q{UniformReal(rng, -5, 35), UniformReal(rng, -5, 35)};
            auto dist = [&](const int k) { return PointDistance(pts[static_cast<std::size_t>(k)], q); };
            const int exclude = static_cast<int>(UniformInt(rng, 0, 2999));
            EXPECT_EQ(gnat.Nearest(dist), linear.Nearest(dist));
            EXPECT_EQ(gnat.KNearest(dist, 10, exclude), linear.KNearest(dist, 10, exclude));
        }
    }

    TEST(Gnat, IdenticalPointsDoNotRecurseForever)
    {
        std::vector<Point2> pts(5000, Point2{1, 1});
        pts.push_back({3, 3});
        Gnat gnat(GnatOptions{.max_leaf = 4});
        auto pair_dist = [&](const int a, const int b) { return PointDistance(pts[static_cast<std::size_t>(a)], pts[static_cast<std::size_t>(b)]); };
        for(int i = 0; i < static_cast<int>(pts.size()); ++i)
            gnat.Add(i, pair_dist);
        auto dist = [&](const int k) { return PointDistance(pts[static_cast<std::size_t>(k)], Point2{1, 1}); };
        EXPECT_EQ(gnat.Nearest(dist), 0);  // all tie at distance 0: smallest key
        auto far = [&](const int k) { return PointDistance(pts[static_cast<std::size_t>(k)], Point2{4, 4}); };
        EXPECT_EQ(gnat.Nearest(far), 5000);
    }

    TEST(Gnat, EmptyAndClear)
    {
        Gnat gnat;
        auto dist = [](int) { return 0.0; };
        EXPECT_EQ(gnat.Nearest(dist), kNone);
        gnat.Add(0, [](int, int) { return 0.0; });
        EXPECT_EQ(gnat.Nearest(dist), 0);
        gnat.Clear();
        EXPECT_EQ(gnat.Size(), 0u);
        EXPECT_EQ(gnat.Nearest(dist), kNone);
    }
}
