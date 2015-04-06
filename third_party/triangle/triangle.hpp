#pragma once
// Minimal, dependency-free interface to the vendored Shewchuk Triangle.
#include <string>
#include <vector>

namespace le_tp
{
    struct TriangulationInput
    {
        bool                conforming_delaunay = false;
        double              min_angle_deg       = -1;  // <= 0 : no quality constraint
        double              max_area            = -1;  // <= 0 : no area constraint
        bool                want_neighbors      = true;
        std::vector<double> vertices;              // x0 y0 x1 y1 ... (outer contour first, then holes)
        std::vector<int>    vertices_per_contour;  // outer contour + one entry per hole contour
        std::vector<double> points_inside_holes;   // x y per hole
    };

    struct TriangulationOutput
    {
        std::vector<double> vertices;   // x y per vertex
        std::vector<int>    triangles;  // 3 vertex indices per triangle
        std::vector<int>    neighbors;  // 3 triangle indices per triangle (-1 = none)
    };

    TriangulationOutput TriangulatePolygonWithHoles(const TriangulationInput& in);
}
