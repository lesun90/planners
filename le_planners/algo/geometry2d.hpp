#pragma once
// Planar segment predicates and distances. Standard library only.

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace le_planners::algo
{
    [[nodiscard]] inline double PointSegmentDistanceSquared(const Point2& p, const Point2& a, const Point2& b)
    {
        const double vx = b[0] - a[0];
        const double vy = b[1] - a[1];
        const double l2 = vx * vx + vy * vy;
        double       t  = l2 > 0 ? ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / l2 : 0;
        t               = std::clamp(t, 0.0, 1.0);
        const double dx = a[0] + t * vx - p[0];
        const double dy = a[1] + t * vy - p[1];
        return dx * dx + dy * dy;
    }

    [[nodiscard]] inline bool SegmentsIntersect(const Point2& p1, const Point2& q1, const Point2& p2, const Point2& q2)
    {
        auto orient = [](const Point2& p, const Point2& q, const Point2& r)
        {
            const double v = (q[1] - p[1]) * (r[0] - q[0]) - (q[0] - p[0]) * (r[1] - q[1]);
            return v == 0 ? 0 : (v > 0 ? 1 : 2);
        };
        auto on_segment = [](const Point2& p, const Point2& q, const Point2& r)
        {
            return q[0] <= std::max(p[0], r[0]) && q[0] >= std::min(p[0], r[0]) &&
                   q[1] <= std::max(p[1], r[1]) && q[1] >= std::min(p[1], r[1]);
        };
        const int o1 = orient(p1, q1, p2);
        const int o2 = orient(p1, q1, q2);
        const int o3 = orient(p2, q2, p1);
        const int o4 = orient(p2, q2, q1);
        if(o1 != o2 && o3 != o4)
            return true;
        if(o1 == 0 && on_segment(p1, p2, q1))
            return true;
        if(o2 == 0 && on_segment(p1, q2, q1))
            return true;
        if(o3 == 0 && on_segment(p2, p1, q2))
            return true;
        if(o4 == 0 && on_segment(p2, q1, q2))
            return true;
        return false;
    }

    /// Distance between segments [p1,p2] and [p3,p4].
    [[nodiscard]] inline double SegmentDistance(const Point2& p1, const Point2& p2, const Point2& p3, const Point2& p4)
    {
        if(SegmentsIntersect(p1, p2, p3, p4))
            return 0;
        const double d1 = PointSegmentDistanceSquared(p1, p3, p4);
        const double d2 = PointSegmentDistanceSquared(p2, p3, p4);
        const double d3 = PointSegmentDistanceSquared(p3, p1, p2);
        const double d4 = PointSegmentDistanceSquared(p4, p1, p2);
        return std::sqrt(std::min({d1, d2, d3, d4}));
    }

    /// True if p is inside the convex counter-clockwise polygon `poly`, or
    /// on its boundary (within `eps`).
    [[nodiscard]] inline bool InsideConvex(const Point2& p, const std::vector<Point2>& poly, const double eps = 1e-9)
    {
        const std::size_t n = poly.size();
        for(std::size_t i = 0; i < n; ++i)
        {
            const Point2& a = poly[i];
            const Point2& b = poly[(i + 1) % n];
            if((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < -eps * PointDistance(a, b))
                return false;
        }
        return n >= 3;
    }
}
