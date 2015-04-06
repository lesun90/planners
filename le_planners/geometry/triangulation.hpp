#pragma once
// Constrained Delaunay triangulation of a rectangle with polygonal holes
// (wraps the vendored Shewchuk Triangle).

#include "le_planners/geometry/polygon.hpp"

#include <array>
#include <vector>

namespace le_planners::geometry
{
    struct TriangulationOptions
    {
        bool   conforming_delaunay = false;
        double min_angle_deg       = 20;   // <= 0 disables the quality constraint
        double max_area            = 100;  // <= 0 disables the area constraint
    };

    struct Triangulation
    {
        std::vector<Point2>             vertices;
        std::vector<std::array<int, 3>> triangles;
        std::vector<std::array<int, 3>> neighbors;  // -1 = boundary

        [[nodiscard]] Polygon TrianglePolygon(int t) const;
    };

    /// Triangulates `outer` minus the `holes`.
    [[nodiscard]] Triangulation TriangulateWithHoles(const Polygon& outer, const std::vector<Polygon>& holes,
                                                     const TriangulationOptions& opt);
}
