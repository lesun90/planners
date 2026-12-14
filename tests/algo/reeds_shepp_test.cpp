// Reeds-Shepp paths (le_planners/algo/reeds_shepp.hpp): properties that hold
// for the shortest paths of a car that drives both ways.
#include "le_planners/algo/connector.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/reeds_shepp.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace le_planners::algo::testing
{
    namespace
    {
        constexpr double kPi = std::numbers::pi;

        double AngleDiff(const double a, const double b) { return std::abs(AngleNormalize(a - b, -kPi)); }

        Cfg RandomCfg(Rng& rng, const double extent)
        {
            return {UniformReal(rng, -extent, extent), UniformReal(rng, -extent, extent), UniformReal(rng, -kPi, kPi)};
        }

        void ExpectEndsAt(const ReedsSheppConnector::Path& p, const Cfg& a, const Cfg& b, const double tol)
        {
            const Cfg s = p.At(0), e = p.At(p.Length());
            EXPECT_NEAR(s[0], a[0], tol);
            EXPECT_NEAR(s[1], a[1], tol);
            EXPECT_LT(AngleDiff(s[2], a[2]), tol);
            EXPECT_NEAR(e[0], b[0], tol) << "from " << a[0] << " " << a[1] << " " << a[2] << " to " << b[0] << " "
                                         << b[1] << " " << b[2];
            EXPECT_NEAR(e[1], b[1], tol);
            EXPECT_LT(AngleDiff(e[2], b[2]), tol);
        }
    }

    TEST(ReedsSheppConnector, StraightAheadAndBack)
    {
        const ReedsSheppConnector rs(2.0);
        const auto                ahead = rs.Connect({0, 0, 0}, {10, 0, 0});
        EXPECT_NEAR(ahead.Length(), 10, 1e-9);
        EXPECT_EQ(ahead.Gear(5), 1);
        const auto back = rs.Connect({0, 0, 0}, {-10, 0, 0});
        EXPECT_NEAR(back.Length(), 10, 1e-9);
        EXPECT_EQ(back.Gear(5), -1);
        EXPECT_EQ(back.Cusps(), 0);
    }

    TEST(ReedsSheppConnector, QuarterTurn)
    {
        const ReedsSheppConnector rs(3.0);
        const auto                p = rs.Connect({0, 0, 0}, {3, 3, kPi / 2});
        EXPECT_NEAR(p.Length(), 3 * kPi / 2, 1e-9);
        ExpectEndsAt(p, {0, 0, 0}, {3, 3, kPi / 2}, 1e-9);
    }

    TEST(ReedsSheppConnector, SidewaysStepNeedsACusp)
    {
        // One metre to the left, same heading: a car must go forth and back.
        const ReedsSheppConnector rs(1.0);
        const auto                p = rs.Connect({0, 0, 0}, {0, 1, 0});
        ExpectEndsAt(p, {0, 0, 0}, {0, 1, 0}, 1e-9);
        EXPECT_GE(p.Cusps(), 1);
    }

    TEST(ReedsSheppConnector, RandomPathsEndAtTheGoal)
    {
        const ReedsSheppConnector rs(2.5);
        Rng                       rng(1);
        for(int i = 0; i < 5000; ++i)
        {
            const Cfg  a = RandomCfg(rng, 15), b = RandomCfg(rng, 15);
            const auto p = rs.Connect(a, b);
            ASSERT_LT(p.Length(), kInfinity);
            ExpectEndsAt(p, a, b, 1e-6);
            if(HasFailure())
                break;
        }
    }

    TEST(ReedsSheppConnector, BetweenTheStraightLineAndDubins)
    {
        const ReedsSheppConnector rs(2.0);
        const DubinsConnector     dubins(2.0);
        Rng                       rng(2);
        for(int i = 0; i < 5000; ++i)
        {
            const Cfg a = RandomCfg(rng, 20), b = RandomCfg(rng, 20);
            const double l = rs.Connect(a, b).Length();
            EXPECT_GE(l, std::hypot(b[0] - a[0], b[1] - a[1]) - 1e-9);
            EXPECT_LE(l, dubins.Connect(a, b).Length() + 1e-9);
        }
    }

    TEST(ReedsSheppConnector, SymmetricInDirection)
    {
        // Any path from a to b, driven in reverse, goes from b to a: the
        // shortest lengths are equal. A missing word breaks this.
        const ReedsSheppConnector rs(1.5);
        Rng                       rng(3);
        for(int i = 0; i < 5000; ++i)
        {
            const Cfg a = RandomCfg(rng, 10), b = RandomCfg(rng, 10);
            EXPECT_NEAR(rs.Connect(a, b).Length(), rs.Connect(b, a).Length(), 1e-7);
        }
    }

    TEST(ReedsSheppConnector, ReflectionAndTimeFlip)
    {
        const ReedsSheppConnector rs(1.0);
        Rng                       rng(4);
        for(int i = 0; i < 3000; ++i)
        {
            const Cfg    g = RandomCfg(rng, 8);
            const double l = rs.Connect({0, 0, 0}, g).Length();
            EXPECT_NEAR(l, rs.Connect({0, 0, 0}, {g[0], -g[1], -g[2]}).Length(), 1e-7);  // left <-> right
            EXPECT_NEAR(l, rs.Connect({0, 0, 0}, {-g[0], g[1], -g[2]}).Length(), 1e-7);  // forward <-> backward
        }
    }

    TEST(ReedsSheppConnector, PrefixesAreShortestPaths)
    {
        // Optimal substructure: a prefix of a shortest path is no longer than
        // the shortest path to its end. RRT* and the analytic expansion of
        // Hybrid A* rely on it.
        const ReedsSheppConnector rs(2.0);
        Rng                       rng(5);
        for(int i = 0; i < 2000; ++i)
        {
            const Cfg    a = RandomCfg(rng, 12), b = RandomCfg(rng, 12);
            const auto   p = rs.Connect(a, b);
            const double s = UniformReal(rng, 0, p.Length());
            EXPECT_LE(rs.Connect(a, p.At(s)).Length(), s + 1e-6);
        }
    }

    TEST(ReedsSheppConnector, ContinuousAndGearMatchesMotion)
    {
        const ReedsSheppConnector rs(2.0);
        Rng                       rng(6);
        constexpr double          ds = 0.05;
        for(int i = 0; i < 300; ++i)
        {
            const Cfg  a = RandomCfg(rng, 10), b = RandomCfg(rng, 10);
            const auto p = rs.Connect(a, b);
            int        switches = 0, gear = p.Gear(0);
            Cfg        prev = p.At(0);
            for(double s = ds; s <= p.Length(); s += ds)
            {
                const Cfg c = p.At(s);
                EXPECT_LE(std::hypot(c[0] - prev[0], c[1] - prev[1]), ds + 1e-9);
                // The car moves along its heading when the gear is +1.
                const double along = (c[0] - prev[0]) * std::cos(prev[2]) + (c[1] - prev[1]) * std::sin(prev[2]);
                if(std::abs(along) > 0.5 * ds)
                {
                    EXPECT_EQ(along > 0 ? 1 : -1, p.Gear(s - 0.5 * ds));
                }
                if(p.Gear(s) != gear)
                {
                    ++switches;
                    gear = p.Gear(s);
                }
                prev = c;
            }
            // Sampling misses a switch to a segment shorter than ds.
            EXPECT_LE(switches, p.Cusps());
        }
    }

    TEST(ReedsSheppConnector, ConnectAllHoldsTheShortestAndOnlyValidPaths)
    {
        const ReedsSheppConnector rs(2.0);
        Rng                       rng(7);
        for(int i = 0; i < 500; ++i)
        {
            const Cfg  a = RandomCfg(rng, 10), b = RandomCfg(rng, 10);
            const auto all = rs.ConnectAll(a, b);
            ASSERT_FALSE(all.empty());
            double shortest = kInfinity;
            for(const auto& p : all)
            {
                ExpectEndsAt(p, a, b, 1e-6);
                shortest = std::min(shortest, p.Length());
            }
            EXPECT_NEAR(shortest, rs.Connect(a, b).Length(), 1e-12);
            if(HasFailure())
                break;
        }
    }
}
