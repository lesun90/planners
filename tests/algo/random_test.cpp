// Example: reproducible randomness. Every algorithm takes the generator by
// reference; seed it yourself to make a run repeatable. The helpers give the
// same numbers on every standard library (libstdc++, libc++, MSVC).
#include "le_planners/algo/random.hpp"

#include "le_planners/algo/types.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace le_planners::algo
{
    TEST(Random, SameSeedSameSequence)
    {
        Rng a(7), b(7);
        for(int i = 0; i < 100; ++i)
            EXPECT_EQ(UniformReal(a), UniformReal(b));
    }

    // Reference values from the MT19937-64 definition (checked against the C++
    // standard's 10000th-output value). If these fail, runs are no longer
    // reproducible across platforms.
    TEST(Random, PortableAcrossStandardLibraries)
    {
        Rng a(42);
        EXPECT_EQ(UniformReal(a), 0.755155532954539);
        EXPECT_EQ(UniformReal(a), 0.6390313938546974);
        EXPECT_EQ(UniformReal(a), 0.7521452007480266);

        Rng b(7);
        std::vector<long> ints;
        for(int i = 0; i < 5; ++i)
            ints.push_back(UniformInt(b, 0, 9));
        EXPECT_EQ(ints, (std::vector<long>{7, 9, 1, 8, 1}));

        Rng              c(3);
        std::vector<int> v{0, 1, 2, 3, 4, 5};
        Shuffle(c, v);
        EXPECT_EQ(v, (std::vector<int>{4, 5, 1, 2, 0, 3}));
    }

    TEST(Random, UniformIntIsInclusiveAndToleratesSwappedBounds)
    {
        Rng rng(1);
        for(int i = 0; i < 1000; ++i)
        {
            const long x = UniformInt(rng, 3, 5);
            EXPECT_GE(x, 3);
            EXPECT_LE(x, 5);
            const long y = UniformInt(rng, 5, 3);  // reversed bounds are accepted
            EXPECT_GE(y, 3);
            EXPECT_LE(y, 5);
        }
    }

    TEST(Random, NormalHasItsMeanAndSpread)
    {
        Rng          g(11);
        const int    n = 20000;
        double       sum = 0, squares = 0;
        for(int i = 0; i < n; ++i)
        {
            const double x = Normal(g, 2.0, 1.5);
            sum += x;
            squares += (x - 2.0) * (x - 2.0);
        }
        EXPECT_NEAR(sum / n, 2.0, 0.05);
        EXPECT_NEAR(std::sqrt(squares / n), 1.5, 0.05);
    }

    TEST(Random, SampleInsideShapes)
    {
        Rng rng(2);
        for(int i = 0; i < 1000; ++i)
        {
            const Point2 p = SamplePointInCircle(rng, 1.0, 2.0, 0.5);
            EXPECT_LE(PointDistance(p, {1.0, 2.0}), 0.5 + 1e-12);
            const Point2 q = SamplePointInTriangle(rng, {0, 0}, {1, 0}, {0, 1});
            EXPECT_GE(q[0], -1e-12);
            EXPECT_GE(q[1], -1e-12);
            EXPECT_LE(q[0] + q[1], 1 + 1e-12);
        }
    }

    TEST(Random, PermuteKeepsElements)
    {
        Rng              rng(3);
        std::vector<int> v{0, 1, 2, 3, 4, 5};
        Permute(rng, v);
        std::sort(v.begin(), v.end());
        EXPECT_EQ(v, (std::vector<int>{0, 1, 2, 3, 4, 5}));
    }
}
