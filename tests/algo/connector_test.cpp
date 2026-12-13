// Connectors: the exact local planners of RRT* (le_planners/algo/connector.hpp).
#include "le_planners/algo/connector.hpp"
#include "le_planners/algo/random.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace le_planners::algo::testing
{
    namespace
    {
        constexpr double kPi = std::numbers::pi;

        double AngleDiff(const double a, const double b) { return std::abs(AngleNormalize(a - b, -kPi)); }

        template <typename Path>
        void ExpectEndsAt(const Path& path, const Cfg& a, const Cfg& b, const double tol)
        {
            const Cfg s = path.At(0), e = path.At(path.Length());
            EXPECT_NEAR(s[0], a[0], tol);
            EXPECT_NEAR(s[1], a[1], tol);
            EXPECT_LT(AngleDiff(s[2], a[2]), tol);
            EXPECT_NEAR(e[0], b[0], tol);
            EXPECT_NEAR(e[1], b[1], tol);
            EXPECT_LT(AngleDiff(e[2], b[2]), tol);
        }

        /// No jumps: consecutive samples are at most `ds` apart in (x, y).
        template <typename Path>
        void ExpectContinuous(const Path& path, const double ds)
        {
            Cfg prev = path.At(0);
            for(double s = ds; s <= path.Length(); s += ds)
            {
                const Cfg c = path.At(s);
                EXPECT_LE(std::hypot(c[0] - prev[0], c[1] - prev[1]), ds + 1e-9);
                prev = c;
            }
        }
    }

    TEST(StraightLineConnector, LengthAndEnds)
    {
        const StraightLineConnector line;
        const auto                  p = line.Connect({0, 0, 3.0}, {3, 4, -3.0});
        EXPECT_DOUBLE_EQ(p.Length(), 5);
        ExpectEndsAt(p, {0, 0, 3.0}, {3, 4, -3.0}, 1e-12);
        // The heading turns the short way, through pi, not through 0.
        EXPECT_GT(std::abs(p.At(2.5)[2]), 3.0);
    }

    TEST(DubinsConnector, StraightAheadIsTheDistance)
    {
        const DubinsConnector dubins(2.0);
        EXPECT_NEAR(dubins.Connect({0, 0, 0}, {10, 0, 0}).Length(), 10, 1e-9);
    }

    TEST(DubinsConnector, HalfTurnOnTheCircle)
    {
        // From (0, 0) heading +x to (0, 2r) heading -x: half a circle to the left.
        const double          r = 1.5;
        const DubinsConnector dubins(r);
        EXPECT_NEAR(dubins.Connect({0, 0, 0}, {0, 2 * r, kPi}).Length(), kPi * r, 1e-9);
    }

    TEST(DubinsConnector, RandomPairsEndAtTheGoalAndAreNoShorterThanTheLine)
    {
        Rng                   rng(3);
        const DubinsConnector dubins(1.0);
        for(int i = 0; i < 2000; ++i)
        {
            const Cfg a{UniformReal(rng, -10, 10), UniformReal(rng, -10, 10), UniformReal(rng, -kPi, kPi)};
            const Cfg b{UniformReal(rng, -10, 10), UniformReal(rng, -10, 10), UniformReal(rng, -kPi, kPi)};
            const auto p = dubins.Connect(a, b);
            ASSERT_TRUE(std::isfinite(p.Length()));
            EXPECT_GE(p.Length(), std::hypot(b[0] - a[0], b[1] - a[1]) - 1e-9);
            ExpectEndsAt(p, a, b, 1e-6);
            if(i < 50)
                ExpectContinuous(p, 0.1);
        }
    }

    // RRT* cuts a path at its step size, then connects again to the cut point:
    // the second path must be the first's prefix (optimal substructure).
    TEST(DubinsConnector, PrefixOfAPathIsTheShortestPathToItsEnd)
    {
        Rng                   rng(5);
        const DubinsConnector dubins(1.0);
        for(int i = 0; i < 500; ++i)
        {
            const Cfg  a{0, 0, UniformReal(rng, -kPi, kPi)};
            const Cfg  b{UniformReal(rng, -10, 10), UniformReal(rng, -10, 10), UniformReal(rng, -kPi, kPi)};
            const auto p   = dubins.Connect(a, b);
            const double s = UniformReal(rng, 0, p.Length());
            EXPECT_NEAR(dubins.Connect(a, p.At(s)).Length(), s, 1e-6);
        }
    }
}
