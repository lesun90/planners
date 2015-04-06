#include "le_planners/geometry/polygon.hpp"

#include "le_planners/algo/geometry2d.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace le_planners::geometry
{
    namespace
    {
        double Cross(const Point2& o, const Point2& a, const Point2& b)
        {
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
        }

        bool PointInTriangle(const Point2& p, const Point2& a, const Point2& b, const Point2& c)
        {
            // Inclusive: a point on an edge counts as inside.
            const double d1  = Cross(a, b, p);
            const double d2  = Cross(b, c, p);
            const double d3  = Cross(c, a, p);
            const bool   neg = (d1 < 0) || (d2 < 0) || (d3 < 0);
            const bool   pos = (d1 > 0) || (d2 > 0) || (d3 > 0);
            return !(neg && pos);
        }
    }

    Polygon::Polygon(std::vector<Point2> vertices) : v_(std::move(vertices)) {}

    Polygon Polygon::FromBox(const double minx, const double miny, const double maxx, const double maxy)
    {
        return Polygon({{minx, miny}, {maxx, miny}, {maxx, maxy}, {minx, maxy}});
    }

    double Polygon::SignedArea() const
    {
        double a = 0;
        for(std::size_t i = 0, n = v_.size(); i < n; ++i)
        {
            const auto& p = v_[i];
            const auto& q = v_[(i + 1) % n];
            a += p[0] * q[1] - q[0] * p[1];
        }
        return 0.5 * a;
    }

    double Polygon::Area() const { return std::fabs(SignedArea()); }

    void Polygon::MakeCCW()
    {
        if(!IsCCW())
            std::reverse(v_.begin(), v_.end());
    }

    bool Polygon::IsConvex() const
    {
        const std::size_t n = v_.size();
        if(n < 4)
            return true;
        int sign = 0;
        for(std::size_t i = 0; i < n; ++i)
        {
            const double c = Cross(v_[i], v_[(i + 1) % n], v_[(i + 2) % n]);
            if(c == 0)
                continue;
            const int s = c > 0 ? 1 : -1;
            if(sign == 0)
                sign = s;
            else if(s != sign)
                return false;
        }
        return true;
    }

    Box2 Polygon::BoundingBox() const
    {
        Box2 b{{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()},
               {-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}};
        for(const auto& p : v_)
        {
            b.min[0] = std::min(b.min[0], p[0]);
            b.min[1] = std::min(b.min[1], p[1]);
            b.max[0] = std::max(b.max[0], p[0]);
            b.max[1] = std::max(b.max[1], p[1]);
        }
        return b;
    }

    Point2 Polygon::Centroid() const
    {
        Point2 c{0, 0};
        for(const auto& p : v_)
        {
            c[0] += p[0];
            c[1] += p[1];
        }
        const double n = static_cast<double>(std::max<std::size_t>(1, v_.size()));
        return {c[0] / n, c[1] / n};
    }

    bool Polygon::Contains(const Point2& p) const
    {
        const int n = static_cast<int>(v_.size());
        if(n == 3)
            return PointInTriangle(p, v_[0], v_[1], v_[2]);
        int  lcross = 0;
        int  rcross = 0;
        for(int i = 0; i < n; ++i)
        {
            const auto& a = v_[static_cast<std::size_t>(i)];
            if(a[0] == p[0] && a[1] == p[1])
                return true;
            const auto& b     = v_[static_cast<std::size_t>((i + n - 1) % n)];
            const bool  testr = (a[1] > p[1]) != (b[1] > p[1]);
            const bool  testl = (a[1] < p[1]) != (b[1] < p[1]);
            double      x     = 0;
            if(testr || testl)
                x = (a[0] * b[1] - b[0] * a[1] + p[1] * (b[0] - a[0])) / (b[1] - a[1]);
            if(testr && x > p[0])
                ++rcross;
            if(testl && x < p[0])
                ++lcross;
        }
        if((rcross & 1) != (lcross & 1))
            return true;
        return (rcross & 1) != 0;
    }

    std::vector<std::array<int, 3>> Polygon::Triangulate() const
    {
        std::vector<std::array<int, 3>> tris;
        const int                       n = static_cast<int>(v_.size());
        if(n < 3)
            return tris;
        std::vector<int> idx(static_cast<std::size_t>(n));
        for(int i = 0; i < n; ++i)
            idx[static_cast<std::size_t>(i)] = i;
        const double orient = SignedArea() >= 0 ? 1.0 : -1.0;
        int          guard  = 0;
        while(idx.size() > 3 && guard < 10 * n)
        {
            bool clipped = false;
            for(std::size_t k = 0; k < idx.size(); ++k)
            {
                const int ia = idx[(k + idx.size() - 1) % idx.size()];
                const int ib = idx[k];
                const int ic = idx[(k + 1) % idx.size()];
                const auto& a = v_[static_cast<std::size_t>(ia)];
                const auto& b = v_[static_cast<std::size_t>(ib)];
                const auto& c = v_[static_cast<std::size_t>(ic)];
                if(orient * Cross(a, b, c) <= 0)
                    continue;  // reflex
                bool ear = true;
                for(const int j : idx)
                    if(j != ia && j != ib && j != ic && PointInTriangle(v_[static_cast<std::size_t>(j)], a, b, c))
                    {
                        ear = false;
                        break;
                    }
                if(!ear)
                    continue;
                tris.push_back({ia, ib, ic});
                idx.erase(idx.begin() + static_cast<long>(k));
                clipped = true;
                break;
            }
            if(!clipped)
                break;  // degenerate input: fall back to a fan below
            ++guard;
        }
        if(idx.size() == 3)
            tris.push_back({idx[0], idx[1], idx[2]});
        else
            for(std::size_t k = 1; k + 1 < idx.size(); ++k)
                tris.push_back({idx[0], idx[k], idx[k + 1]});
        return tris;
    }

    Point2 Polygon::SomePointInside() const
    {
        if(IsConvex())
            return Centroid();
        const auto tris = Triangulate();
        if(tris.empty())
            return Centroid();
        const auto& t = tris.front();
        const auto& a = v_[static_cast<std::size_t>(t[0])];
        const auto& b = v_[static_cast<std::size_t>(t[1])];
        const auto& c = v_[static_cast<std::size_t>(t[2])];
        return {(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0};
    }

    Point2 Polygon::SampleInside(algo::Rng& rng) const
    {
        const auto tris = Triangulate();
        if(tris.empty())
            return Centroid();
        std::vector<double> areas;
        double              total = 0;
        for(const auto& t : tris)
        {
            const double a = 0.5 * std::fabs(Cross(v_[static_cast<std::size_t>(t[0])], v_[static_cast<std::size_t>(t[1])],
                                                    v_[static_cast<std::size_t>(t[2])]));
            areas.push_back(a);
            total += a;
        }
        const double r = algo::UniformReal(rng, 0, total);
        double       w = 0;
        std::size_t  k = tris.size() - 1;
        for(std::size_t i = 0; i < tris.size(); ++i)
        {
            w += areas[i];
            if(w >= r)
            {
                k = i;
                break;
            }
        }
        return algo::SamplePointInTriangle(rng, v_[static_cast<std::size_t>(tris[k][0])],
                                           v_[static_cast<std::size_t>(tris[k][1])],
                                           v_[static_cast<std::size_t>(tris[k][2])]);
    }

    Polygon Polygon::Transformed(const Cfg& tr) const
    {
        const double c = std::cos(tr[2]);
        const double s = std::sin(tr[2]);
        std::vector<Point2> out;
        out.reserve(v_.size());
        for(const auto& p : v_)
            out.push_back({tr[0] + c * p[0] - s * p[1], tr[1] + s * p[0] + c * p[1]});
        return Polygon(std::move(out));
    }

    bool Polygon::IntersectsSegment(const Point2& a, const Point2& b) const
    {
        for(std::size_t i = 0, n = v_.size(); i < n; ++i)
            if(SegmentsIntersect(a, b, v_[i], v_[(i + 1) % n]))
                return true;
        return false;
    }

    bool SegmentsIntersect(const Point2& p1, const Point2& q1, const Point2& p2, const Point2& q2)
    {
        return algo::SegmentsIntersect(p1, q1, p2, q2);
    }

    double PointSegmentDistanceSquared(const Point2& p, const Point2& a, const Point2& b)
    {
        return algo::PointSegmentDistanceSquared(p, a, b);
    }

    double SegmentSegmentDistance(const Point2& p1, const Point2& q1, const Point2& p2, const Point2& q2)
    {
        return algo::SegmentDistance(p1, q1, p2, q2);
    }

    bool BoundariesIntersect(const Polygon& a, const Polygon& b)
    {
        const auto& va = a.Vertices();
        const auto& vb = b.Vertices();
        for(std::size_t i = 0, n = va.size(); i < n; ++i)
            for(std::size_t j = 0, m = vb.size(); j < m; ++j)
                if(SegmentsIntersect(va[i], va[(i + 1) % n], vb[j], vb[(j + 1) % m]))
                    return true;
        return false;
    }

    bool BoxesOverlap(const Box2& a, const Box2& b)
    {
        return a.min[0] <= b.max[0] && b.min[0] <= a.max[0] && a.min[1] <= b.max[1] && b.min[1] <= a.max[1];
    }

    bool PolygonsIntersect(const Polygon& a, const Polygon& b)
    {
        if(a.Empty() || b.Empty() || !BoxesOverlap(a.BoundingBox(), b.BoundingBox()))
            return false;
        if(BoundariesIntersect(a, b))
            return true;
        return a.Contains(b.Vertices().front()) || b.Contains(a.Vertices().front());
    }

    bool PolygonInside(const Polygon& inner, const Polygon& outer)
    {
        if(BoundariesIntersect(inner, outer))
            return false;
        for(const auto& p : inner.Vertices())
            if(!outer.Contains(p))
                return false;
        return true;
    }

    double PolygonDistance(const Polygon& a, const Polygon& b)
    {
        if(PolygonsIntersect(a, b))
            return 0;
        double      d  = std::numeric_limits<double>::infinity();
        const auto& va = a.Vertices();
        const auto& vb = b.Vertices();
        for(std::size_t i = 0, n = va.size(); i < n; ++i)
            for(std::size_t j = 0, m = vb.size(); j < m; ++j)
                d = std::min(d, SegmentSegmentDistance(va[i], va[(i + 1) % n], vb[j], vb[(j + 1) % m]));
        return d;
    }

    bool HaveCommonEdge(const Polygon& a, const Polygon& b, const double tol)
    {
        const auto& va = a.Vertices();
        const auto& vb = b.Vertices();
        auto        same = [tol](const Point2& p, const Point2& q)
        {
            return std::fabs(p[0] - q[0]) <= tol && std::fabs(p[1] - q[1]) <= tol;
        };
        for(std::size_t i = 0, n = va.size(); i < n; ++i)
        {
            const auto& p1 = va[i];
            const auto& p2 = va[(i + 1) % n];
            for(std::size_t j = 0, m = vb.size(); j < m; ++j)
            {
                const auto& q1 = vb[j];
                const auto& q2 = vb[(j + 1) % m];
                if((same(p1, q1) && same(p2, q2)) || (same(p1, q2) && same(p2, q1)))
                    return true;
            }
        }
        return false;
    }
}
