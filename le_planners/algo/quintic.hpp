#pragma once
// A quintic polynomial l(s) between two SL states (frenet.hpp): it meets the
// offset, its slope and its second derivative at both ends, so a chain of them
// has no jump in curvature. Standard library only.

#include "le_planners/algo/frenet.hpp"

#include <array>

namespace le_planners::algo
{
    class Quintic
    {
    public:
        Quintic() = default;
        /// From a to b; b must lie ahead (b.s > a.s). dddl is not matched: six
        /// coefficients meet six conditions.
        Quintic(const SlState& a, const SlState& b) : s0_(a.s), s1_(b.s)
        {
            const double t = b.s - a.s, t2 = t * t, t3 = t2 * t;
            // What the constant, linear and quadratic terms leave to do at the end.
            const double h = b.l - (a.l + a.dl * t + 0.5 * a.ddl * t2);
            const double v = b.dl - (a.dl + a.ddl * t);
            const double w = b.ddl - a.ddl;
            c_ = {a.l,
                  a.dl,
                  0.5 * a.ddl,
                  (10 * h - 4 * v * t + 0.5 * w * t2) / t3,
                  (-15 * h + 7 * v * t - w * t2) / (t3 * t),
                  (6 * h - 3 * v * t + 0.5 * w * t2) / (t3 * t2)};
        }

        [[nodiscard]] double Start() const { return s0_; }
        [[nodiscard]] double End() const { return s1_; }

        [[nodiscard]] SlState At(const double s) const
        {
            const double u = s - s0_;
            const auto&  c = c_;
            return {.s    = s,
                    .l    = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5])))),
                    .dl   = c[1] + u * (2 * c[2] + u * (3 * c[3] + u * (4 * c[4] + u * 5 * c[5]))),
                    .ddl  = 2 * c[2] + u * (6 * c[3] + u * (12 * c[4] + u * 20 * c[5])),
                    .dddl = 6 * c[3] + u * (24 * c[4] + u * 60 * c[5])};
        }

    private:
        double                s0_ = 0, s1_ = 0;
        std::array<double, 6> c_{};
    };
}
