#pragma once
// Planar workspace: bounds, obstacles, boundary walls, robot starts and goals.
// Collision checks are exact 2-D polygon tests (docs/DECISIONS.md).

#include "le_planners/algo/types.hpp"
#include "le_planners/geometry/grid.hpp"
#include "le_planners/geometry/polygon.hpp"

#include <optional>
#include <string>
#include <vector>

namespace le_planners
{
    using algo::Cfg;
    using algo::Disc;
    using algo::Point2;
    using geometry::Polygon;

    struct CameraHint
    {
        std::array<double, 3> eye{0, 0, 100};
        std::array<double, 3> center{0, 0, 0};
    };

    class Scene
    {
    public:
        /// Bounds and the coarse grid used for point location (the `Grid2` line of the scene file).
        geometry::Grid2       grid;
        std::vector<Polygon>  obstacles;  // CCW polygons
        std::vector<Polygon>  walls;      // boundary walls (collide, but are not triangulation holes)
        std::vector<Cfg>      starts;     // one per robot
        std::vector<Disc>     goals;      // one per robot (centre + radius)
        std::optional<CameraHint> camera;
        std::string           name;

        /// Four walls of `thickness` centred on the
        /// rectangle [xmin, xmax] x [ymin, ymax].
        void AddBoundaryWalls(double xmin, double ymin, double xmax, double ymax, double thickness);
        /// Four walls just outside the grid.
        void AddOuterWalls(double thickness);

        [[nodiscard]] bool   Collides(const Polygon& shape) const;  // obstacles + walls
        [[nodiscard]] double Distance(const Polygon& shape) const;  // min distance to obstacles + walls
        /// Segment blocked by an obstacle polygon (walls excluded).
        [[nodiscard]] bool SegmentBlocked(const Point2& a, const Point2& b) const;

        [[nodiscard]] Point2 Min() const { return grid.Min(); }
        [[nodiscard]] Point2 Max() const { return grid.Max(); }
        [[nodiscard]] std::size_t NumRobots() const { return starts.size(); }
    };
}
