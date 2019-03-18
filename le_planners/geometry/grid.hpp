#pragma once
// Uniform 2-D grid. Point -> cell lookups clamp to the grid.

#include "le_planners/algo/types.hpp"
#include "le_planners/geometry/polygon.hpp"

#include <array>
#include <vector>

namespace le_planners::geometry
{
    class Grid2
    {
    public:
        Grid2() = default;
        Grid2(int dimx, int dimy, double minx, double miny, double maxx, double maxy);

        [[nodiscard]] int           NumCells() const { return dims_[0] * dims_[1]; }
        [[nodiscard]] std::array<int, 2> Dims() const { return dims_; }
        [[nodiscard]] Point2        Min() const { return min_; }
        [[nodiscard]] Point2        Max() const { return max_; }
        [[nodiscard]] std::array<int, 2> Coords(const Point2& p) const;
        [[nodiscard]] int           CellId(const Point2& p) const;
        [[nodiscard]] int           CellIdFromCoords(const std::array<int, 2>& c) const { return c[0] + dims_[0] * c[1]; }
        [[nodiscard]] Box2          Cell(const std::array<int, 2>& c) const;
        [[nodiscard]] Box2          CellFromId(int id) const;
        [[nodiscard]] bool          Inside(const Point2& p) const;

        /// Cells fully inside / intersecting a polygon.
        void OccupiedCells(const Polygon& poly, std::vector<int>& inside, std::vector<int>& intersect) const;

    private:
        std::array<int, 2> dims_{1, 1};
        Point2             min_{0, 0};
        Point2             max_{1, 1};
        Point2             unit_{1, 1};
    };
}
