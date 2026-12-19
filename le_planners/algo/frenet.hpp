#pragma once
// SL (Frenet) coordinates along the reference line of a road: s is the
// distance along the line, l the distance to its left. A planner on a road
// works in SL, where every road is straight. Standard library only.
//
// The line is a chain of segments whose curvature changes linearly (straight
// lines, arcs and clothoids), so its curvature has no jumps and neither has
// the curvature of a path that is smooth in SL. The conversions are those of
// Werling et al., "Optimal trajectory generation for dynamic street scenarios
// in a Frenet frame", ICRA 2010, with l a function of s.

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    /// A point of a path in SL: where it is, and the derivatives of l by s.
    struct SlState
    {
        double s    = 0;
        double l    = 0;
        double dl   = 0;
        double ddl  = 0;
        double dddl = 0;
    };

    /// A configuration and the curvature of the path through it (left positive).
    struct PathPoint
    {
        Cfg    cfg{};
        double curvature = 0;
    };

    class ReferenceLine
    {
    public:
        /// A stretch of road: the curvature goes linearly from that of the
        /// segment before (0 for the first) to `end_curvature`.
        struct Segment
        {
            double length        = 0;
            double end_curvature = 0;
        };

        /// The line at one s. `dkappa` is the derivative of the curvature by s.
        struct Point
        {
            double s = 0, x = 0, y = 0, theta = 0, kappa = 0, dkappa = 0;
        };

        ReferenceLine() = default;
        ReferenceLine(const Cfg& start, const std::vector<Segment>& segments)
        {
            Point p{.s = 0, .x = start[0], .y = start[1], .theta = start[2]};
            for(const auto& seg : segments)
            {
                if(seg.length <= 0)
                    continue;
                p.dkappa    = (seg.end_curvature - p.kappa) / seg.length;
                const int n = std::max(1, static_cast<int>(std::ceil(seg.length / kTableStep)));
                for(int i = 0; i < n; ++i)
                {
                    table_.push_back(p);
                    p = Advance(p, seg.length / n);
                }
                p.kappa = seg.end_curvature;  // exactly
            }
            table_.push_back(p);
        }

        [[nodiscard]] bool   Empty() const { return table_.size() < 2; }
        [[nodiscard]] double Length() const { return Empty() ? 0 : table_.back().s; }

        /// The line at s. Before the start and past the end it goes on with
        /// the curvature it has there.
        [[nodiscard]] Point At(const double s) const
        {
            auto it = std::upper_bound(table_.begin(), table_.end(), s, [](const double v, const Point& p) { return v < p.s; });
            if(it != table_.begin())
                --it;
            Point p = *it;
            if(it == table_.begin() && s < p.s)
                p.dkappa = 0;
            if(it + 1 == table_.end())
                p.dkappa = 0;
            return Advance(p, s - p.s);
        }

        /// SL to XY, at a point `r` of the line (At(sl.s)). Valid where
        /// 1 - kappa l > 0: on the line's side of its centre of curvature.
        [[nodiscard]] static PathPoint ToCartesian(const Point& r, const SlState& sl)
        {
            const double q     = 1 - r.kappa * sl.l;
            const double delta = std::atan2(sl.dl, q);
            const double cd    = std::cos(delta);
            const double tan_d = sl.dl / q;
            PathPoint    p;
            p.cfg = {r.x - sl.l * std::sin(r.theta), r.y + sl.l * std::cos(r.theta),
                     AngleNormalize(r.theta + delta, -std::numbers::pi)};
            p.curvature = ((sl.ddl + (r.dkappa * sl.l + r.kappa * sl.dl) * tan_d) * cd * cd / q + r.kappa) * cd / q;
            return p;
        }
        [[nodiscard]] PathPoint ToCartesian(const SlState& sl) const { return ToCartesian(At(sl.s), sl); }

        /// XY to SL: the closest point of the line, then l and its
        /// derivatives from the heading and the curvature there (dddl is 0).
        [[nodiscard]] SlState ToSl(const PathPoint& p) const
        {
            const Point  r = Project(XY(p.cfg));
            SlState      sl;
            sl.s = r.s;
            sl.l = -(p.cfg[0] - r.x) * std::sin(r.theta) + (p.cfg[1] - r.y) * std::cos(r.theta);
            const double q     = 1 - r.kappa * sl.l;
            const double delta = AngleNormalize(p.cfg[2] - r.theta, -std::numbers::pi);
            const double cd    = std::cos(delta);
            const double tan_d = std::tan(delta);
            sl.dl              = q * tan_d;
            sl.ddl = (p.curvature * q / cd - r.kappa) * q / (cd * cd) - (r.dkappa * sl.l + r.kappa * sl.dl) * tan_d;
            return sl;
        }

        /// The closest point of the line to `p`.
        [[nodiscard]] Point Project(const Point2& p) const
        {
            const auto d2 = [&](const Point& r) { return PointDistanceSquared(p, {r.x, r.y}); };
            const auto it = std::min_element(table_.begin(), table_.end(),
                                             [&](const Point& a, const Point& b) { return d2(a) < d2(b); });
            // Newton on (p - r(s)) . t(s) = 0, from the closest point of the table.
            Point r = *it;
            for(int i = 0; i < 10; ++i)
            {
                const double c = std::cos(r.theta), sn = std::sin(r.theta);
                const double along = (p[0] - r.x) * c + (p[1] - r.y) * sn;
                const double side  = -(p[0] - r.x) * sn + (p[1] - r.y) * c;
                const double ds    = along / std::max(0.1, 1 - r.kappa * side);
                if(std::abs(ds) < 1e-12)
                    break;
                r = At(std::clamp(r.s + ds, 0.0, Length()));
            }
            return r;
        }

    private:
        static constexpr double kTableStep = 0.5;

        /// From p on by ds, its curvature changing by dkappa: the heading
        /// exactly, the position by 5-point Gauss-Legendre quadrature.
        [[nodiscard]] static Point Advance(const Point& p, const double ds)
        {
            static constexpr std::pair<double, double> kGauss[] = {{0.0, 0.5688888888888889},
                                                                   {-0.5384693101056831, 0.47862867049936647},
                                                                   {0.5384693101056831, 0.47862867049936647},
                                                                   {-0.9061798459386640, 0.23692688505618908},
                                                                   {0.9061798459386640, 0.23692688505618908}};
            const auto heading = [&](const double u) { return p.theta + u * (p.kappa + 0.5 * p.dkappa * u); };
            Point q = p;
            double cx = 0, cy = 0;
            for(const auto& [x, w] : kGauss)
            {
                const double th = heading(0.5 * ds * (x + 1));
                cx += w * std::cos(th);
                cy += w * std::sin(th);
            }
            q.s += ds;
            q.x += 0.5 * ds * cx;
            q.y += 0.5 * ds * cy;
            q.theta = heading(ds);
            q.kappa += p.dkappa * ds;
            return q;
        }

        std::vector<Point> table_;
    };

    /// A stretch of road and what a car must do on it, all in SL.
    struct Road
    {
        ReferenceLine line;
        double        right      = -1.75;  ///< l of the right edge of the drivable part
        double        left       = 1.75;   ///< l of its left edge
        double        lane_width = 3.5;    ///< of the target lane
        SlState       start{};
        double        target_l = 0;  ///< the centre of the lane to drive in
        double        goal_s   = 0;  ///< the car is done here
        bool          stop     = false;  ///< true: it must end exactly at (goal_s, stop_l), along the road
        double        stop_l   = 0;
    };
}
