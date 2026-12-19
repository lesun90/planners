// SL coordinates (le_planners/algo/frenet.hpp) and the quintic curves between
// two SL states (le_planners/algo/quintic.hpp).
#include "le_planners/algo/frenet.hpp"
#include "le_planners/algo/quintic.hpp"
#include "le_planners/algo/random.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace le_planners::algo
{
    namespace
    {
        /// Straight, then a left and a right bend, joined by clothoids.
        ReferenceLine Curved()
        {
            return ReferenceLine({3, -2, 0.4}, {{10, 0}, {15, 0.05}, {20, 0.05}, {25, -0.04}, {20, -0.04}, {10, 0}});
        }

        double HeadingError(const double a, const double b) { return std::abs(AngleNormalize(a - b, -std::numbers::pi)); }
    }

    TEST(ReferenceLine, AnArcIsACircle)
    {
        const ReferenceLine line({0, 0, 0}, {{1e-9, 0.1}, {30, 0.1}});  // radius 10, centre (0, 10)
        for(double s = 0; s <= 30; s += 0.37)
        {
            const auto p = line.At(s);
            EXPECT_NEAR(p.x, 10 * std::sin(s / 10), 1e-6);
            EXPECT_NEAR(p.y, 10 - 10 * std::cos(s / 10), 1e-6);
            EXPECT_NEAR(p.theta, s / 10, 1e-6);
        }
    }

    TEST(ReferenceLine, PositionHeadingAndCurvatureAgree)
    {
        const ReferenceLine line = Curved();
        EXPECT_NEAR(line.Length(), 100, 1e-9);
        const double h = 1e-5;
        for(double s = 1; s < 99; s += 0.73)
        {
            const auto a = line.At(s - h), p = line.At(s), b = line.At(s + h);
            EXPECT_NEAR((b.x - a.x) / (2 * h), std::cos(p.theta), 1e-6) << s;
            EXPECT_NEAR((b.y - a.y) / (2 * h), std::sin(p.theta), 1e-6) << s;
            EXPECT_NEAR((b.theta - a.theta) / (2 * h), p.kappa, 1e-6) << s;
            EXPECT_NEAR((b.kappa - a.kappa) / (2 * h), p.dkappa, 4e-3) << s;  // it jumps between segments
        }
    }

    TEST(ReferenceLine, SlToXyAndBackIsTheSame)
    {
        Rng rng(1);
        for(const auto& line : {ReferenceLine({1, 2, -0.7}, {{100, 0}}), Curved()})
            for(int i = 0; i < 2000; ++i)
            {
                const SlState a{.s   = UniformReal(rng, 0.5, 99.5),
                                .l   = UniformReal(rng, -6, 6),
                                .dl  = UniformReal(rng, -0.8, 0.8),
                                .ddl = UniformReal(rng, -0.1, 0.1)};
                const SlState b = line.ToSl(line.ToCartesian(a));
                EXPECT_NEAR(b.s, a.s, 1e-7);
                EXPECT_NEAR(b.l, a.l, 1e-7);
                EXPECT_NEAR(b.dl, a.dl, 1e-7);
                EXPECT_NEAR(b.ddl, a.ddl, 1e-7);
            }
    }

    // The heading and the curvature of a path l(s), against those of its
    // points in XY.
    TEST(ReferenceLine, HeadingAndCurvatureOfAPathMatchItsPoints)
    {
        const ReferenceLine line = Curved();
        const Quintic       q({.s = 5, .l = -2, .dl = 0.1}, {.s = 80, .l = 4, .ddl = 0.01});
        const double        h  = 1e-3;
        const auto          xy = [&](const double s) { return line.ToCartesian(q.At(s)).cfg; };
        for(double s = 6; s < 79; s += 0.71)
        {
            const Cfg    a = xy(s - h), b = xy(s + h);
            const auto   p  = line.ToCartesian(q.At(s));
            EXPECT_LT(HeadingError(std::atan2(b[1] - a[1], b[0] - a[0]), p.cfg[2]), 1e-5) << s;
            const double ds = std::hypot(b[0] - a[0], b[1] - a[1]);
            EXPECT_NEAR(AngleNormalize(b[2] - a[2], -std::numbers::pi) / ds, p.curvature, 1e-5) << s;
        }
    }

    TEST(Quintic, MeetsBothEnds)
    {
        Rng rng(2);
        for(int i = 0; i < 500; ++i)
        {
            const auto state = [&](const double s)
            {
                return SlState{.s   = s,
                               .l   = UniformReal(rng, -5, 5),
                               .dl  = UniformReal(rng, -1, 1),
                               .ddl = UniformReal(rng, -0.2, 0.2)};
            };
            const SlState a = state(UniformReal(rng, 0, 50)), b = state(a.s + UniformReal(rng, 1, 40));
            const Quintic q(a, b);
            for(const SlState& want : {a, b})
            {
                const SlState got = q.At(want.s);
                EXPECT_NEAR(got.l, want.l, 1e-8);
                EXPECT_NEAR(got.dl, want.dl, 1e-8);
                EXPECT_NEAR(got.ddl, want.ddl, 1e-8);
            }
        }
    }

    // Why the solution of one planning cycle can be replayed from any point on
    // it: the rest of a quintic is the quintic from there to the same end.
    TEST(Quintic, TheRestOfACurveIsTheCurveFromThere)
    {
        const SlState a{.s = 3, .l = 1, .dl = 0.1}, b{.s = 33, .l = -2.5};
        const Quintic whole(a, b);
        for(const double from : {4.0, 15.3, 32.9})
        {
            const Quintic rest(whole.At(from), b);
            for(double s = from; s <= b.s; s += 0.1)
            {
                EXPECT_NEAR(rest.At(s).l, whole.At(s).l, 1e-9);
                EXPECT_NEAR(rest.At(s).ddl, whole.At(s).ddl, 1e-7);
            }
        }
    }
}
