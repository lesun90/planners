#include "le_planners/scene/scene.hpp"

#include <algorithm>
#include <limits>

namespace le_planners
{
    void Scene::AddBoundaryWalls(const double xmin, const double ymin, const double xmax, const double ymax,
                                 const double t)
    {
        walls.push_back(Polygon::FromBox(xmin, ymin - 0.5 * t, xmax, ymin + 0.5 * t));
        walls.push_back(Polygon::FromBox(xmin, ymax - 0.5 * t, xmax, ymax + 0.5 * t));
        walls.push_back(Polygon::FromBox(xmin - 0.5 * t, ymin, xmin + 0.5 * t, ymax));
        walls.push_back(Polygon::FromBox(xmax - 0.5 * t, ymin, xmax + 0.5 * t, ymax));
    }

    void Scene::AddOuterWalls(const double t)
    {
        const Point2 mn = grid.Min();
        const Point2 mx = grid.Max();
        walls.push_back(Polygon::FromBox(mn[0] - t, mn[1] - t, mx[0] + t, mn[1]));
        walls.push_back(Polygon::FromBox(mn[0] - t, mx[1], mx[0] + t, mx[1] + t));
        walls.push_back(Polygon::FromBox(mn[0] - t, mn[1], mn[0], mx[1]));
        walls.push_back(Polygon::FromBox(mx[0], mn[1], mx[0] + t, mx[1]));
    }

    bool Scene::Collides(const Polygon& shape) const
    {
        const auto bb = shape.BoundingBox();
        auto       hit = [&](const Polygon& p) { return geometry::BoxesOverlap(bb, p.BoundingBox()) && geometry::PolygonsIntersect(shape, p); };
        return std::any_of(obstacles.begin(), obstacles.end(), hit) || std::any_of(walls.begin(), walls.end(), hit);
    }

    double Scene::Distance(const Polygon& shape) const
    {
        double d = std::numeric_limits<double>::infinity();
        for(const auto& p : obstacles)
            d = std::min(d, geometry::PolygonDistance(shape, p));
        for(const auto& p : walls)
            d = std::min(d, geometry::PolygonDistance(shape, p));
        return d;
    }

    bool Scene::SegmentBlocked(const Point2& a, const Point2& b) const
    {
        return std::any_of(obstacles.begin(), obstacles.end(),
                           [&](const Polygon& p) { return p.IntersectsSegment(a, b); });
    }
}
