#pragma once
// 2-D polygon geometry: every scene is 2-D polygons extruded to a constant
// height, so exact planar tests are all collision checking needs
// (docs/DECISIONS.md).

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/types.hpp"

#include <array>
#include <vector>

namespace le_planners::geometry
{
    using algo::Cfg;
    using algo::Point2;

    struct Box2
    {
        Point2 min{};
        Point2 max{};
    };

    class Polygon
    {
    public:
        Polygon() = default;
        explicit Polygon(std::vector<Point2> vertices);

        /// Axis-aligned rectangle.
        static Polygon FromBox(double minx, double miny, double maxx, double maxy);

        [[nodiscard]] const std::vector<Point2>& Vertices() const { return v_; }
        [[nodiscard]] std::size_t                Size() const { return v_.size(); }
        [[nodiscard]] bool                       Empty() const { return v_.empty(); }

        [[nodiscard]] double SignedArea() const;
        [[nodiscard]] double Area() const;
        [[nodiscard]] bool   IsCCW() const { return SignedArea() >= 0; }
        void                 MakeCCW();
        [[nodiscard]] bool   IsConvex() const;
        [[nodiscard]] Box2   BoundingBox() const;
        [[nodiscard]] Point2 Centroid() const;  // vertex average

        /// Point in polygon (crossing rule, vertices count as inside).
        [[nodiscard]] bool Contains(const Point2& p) const;

        /// Centroid if convex, otherwise centroid of the first ear-clipped triangle.
        [[nodiscard]] Point2 SomePointInside() const;

        /// Ear-clipping triangulation of a simple polygon: indices, 3 per triangle.
        [[nodiscard]] std::vector<std::array<int, 3>> Triangulate() const;

        /// Uniform sample (triangle chosen by area).
        [[nodiscard]] Point2 SampleInside(algo::Rng& rng) const;

        /// Polygon transformed by the planar rigid motion (x, y, theta).
        [[nodiscard]] Polygon Transformed(const Cfg& tr) const;

        /// True if the segment [a, b] crosses or touches the boundary.
        [[nodiscard]] bool IntersectsSegment(const Point2& a, const Point2& b) const;

    private:
        std::vector<Point2> v_;
    };

    // ---- predicates and distances -------------------------------------
    [[nodiscard]] bool   SegmentsIntersect(const Point2& p1, const Point2& q1, const Point2& p2, const Point2& q2);
    [[nodiscard]] double PointSegmentDistanceSquared(const Point2& p, const Point2& a, const Point2& b);
    [[nodiscard]] double SegmentSegmentDistance(const Point2& p1, const Point2& q1, const Point2& p2, const Point2& q2);

    /// Boundaries cross (no containment test).
    [[nodiscard]] bool BoundariesIntersect(const Polygon& a, const Polygon& b);
    /// Overlap of two simple polygons (boundary crossing or containment).
    [[nodiscard]] bool PolygonsIntersect(const Polygon& a, const Polygon& b);
    /// Every vertex of `inner` inside `outer` and boundaries do not cross.
    [[nodiscard]] bool PolygonInside(const Polygon& inner, const Polygon& outer);
    /// Minimum distance between two polygons (0 if they overlap).
    [[nodiscard]] double PolygonDistance(const Polygon& a, const Polygon& b);
    [[nodiscard]] bool   BoxesOverlap(const Box2& a, const Box2& b);
    /// True if a and b share an edge (up to tolerance, either orientation).
    [[nodiscard]] bool HaveCommonEdge(const Polygon& a, const Polygon& b, double tol);
}
