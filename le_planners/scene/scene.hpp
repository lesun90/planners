#pragma once
// Planar workspace: bounds, obstacles, boundary walls, robot starts and goals.
// Collision checks are exact 2-D polygon tests.

#include "le_planners/algo/frenet.hpp"
#include "le_planners/algo/types.hpp"
#include "le_planners/geometry/grid.hpp"
#include "le_planners/geometry/polygon.hpp"

#include <optional>
#include <string>
#include <utility>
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

        // ---- parking lots (io/parking.cpp), roads (io/road.cpp) and follow scenes (io/loaders.cpp) ----
        /// Painted lines: drawn on the floor, no collision. Parking: the
        /// spaces' lines. Road: the lanes. Follow: the outline of the tubes.
        std::vector<std::vector<Point2>> markings;
        /// Text on the floor (space names, waypoint numbers).
        std::vector<std::pair<Point2, std::string>> labels;
        /// Parked vehicles: they collide through their footprints, which are
        /// obstacles[parked_obstacle[i]]; a viewer draws them as the robot's
        /// model at parked[i] instead.
        std::vector<Cfg>         parked;
        std::vector<std::size_t> parked_obstacle;
        /// Empty, or one per obstacle: what it is (wall, island, pillar, cone,
        /// parked_car, ...), for drawing.
        std::vector<std::string> obstacle_kinds;
        /// Empty, or one per robot: the pose each robot must end at (the
        /// goal discs above stay, centred on it, for planners that ignore it).
        std::vector<algo::GoalPose> goal_poses;
        /// Road scenes only (io/road.cpp): the reference line, the edges, the
        /// lane to drive in and where to end, in SL.
        std::optional<algo::Road> road;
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
