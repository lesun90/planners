#include "le_planners/geometry/grid.hpp"

#include <algorithm>

namespace le_planners::geometry
{
    Grid2::Grid2(const int dimx, const int dimy, const double minx, const double miny, const double maxx,
                 const double maxy)
        : dims_{std::max(1, dimx), std::max(1, dimy)}, min_{minx, miny}, max_{maxx, maxy}
    {
        unit_ = {(max_[0] - min_[0]) / dims_[0], (max_[1] - min_[1]) / dims_[1]};
    }

    std::array<int, 2> Grid2::Coords(const Point2& p) const
    {
        std::array<int, 2> c{};
        for(int i = 0; i < 2; ++i)
        {
            const int v = static_cast<int>((p[static_cast<std::size_t>(i)] - min_[static_cast<std::size_t>(i)]) /
                                           unit_[static_cast<std::size_t>(i)]);
            c[static_cast<std::size_t>(i)] = std::clamp(v, 0, dims_[static_cast<std::size_t>(i)] - 1);
        }
        return c;
    }

    int Grid2::CellId(const Point2& p) const { return CellIdFromCoords(Coords(p)); }

    Box2 Grid2::Cell(const std::array<int, 2>& c) const
    {
        return {{min_[0] + c[0] * unit_[0], min_[1] + c[1] * unit_[1]},
                {min_[0] + (c[0] + 1) * unit_[0], min_[1] + (c[1] + 1) * unit_[1]}};
    }

    Box2 Grid2::CellFromId(const int id) const { return Cell({id % dims_[0], id / dims_[0]}); }

    bool Grid2::Inside(const Point2& p) const
    {
        return p[0] >= min_[0] && p[0] <= max_[0] && p[1] >= min_[1] && p[1] <= max_[1];
    }

    void Grid2::OccupiedCells(const Polygon& poly, std::vector<int>& inside, std::vector<int>& intersect) const
    {
        inside.clear();
        intersect.clear();
        const Box2 bb = poly.BoundingBox();
        const auto cmin = Coords(bb.min);
        const auto cmax = Coords(bb.max);
        for(int x = cmin[0]; x <= cmax[0]; ++x)
            for(int y = cmin[1]; y <= cmax[1]; ++y)
            {
                const Box2    cell = Cell({x, y});
                const Polygon box  = Polygon::FromBox(cell.min[0], cell.min[1], cell.max[0], cell.max[1]);
                const int     id   = CellIdFromCoords({x, y});
                if(BoundariesIntersect(box, poly))
                    intersect.push_back(id);
                else if(PolygonInside(box, poly))
                    inside.push_back(id);
                else if(PolygonInside(poly, box))
                    intersect.push_back(id);
            }
    }
}
