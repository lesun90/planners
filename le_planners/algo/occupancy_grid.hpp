#pragma once
// An occupancy grid of the plane, and the cost to go from every free cell to
// a goal (8-connected Dijkstra). Standard library only: the framework fills
// the grid from a Scene (planners/common.hpp, OccupancyFromScene), a test
// from its own function.
//
// Search-based planners use the cost to go as the "holonomic with obstacles"
// heuristic (Hybrid A*): it knows the walls, but not the turning radius.

#include "le_planners/algo/graph_search.hpp"
#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    class OccupancyGrid
    {
    public:
        OccupancyGrid() = default;
        /// Cells of side `res` covering [min, max]; all free.
        OccupancyGrid(const Point2& min, const Point2& max, const double res)
            : min_(min), res_(res), nx_(std::max(1, static_cast<int>(std::ceil((max[0] - min[0]) / res)))),
              ny_(std::max(1, static_cast<int>(std::ceil((max[1] - min[1]) / res)))),
              blocked_(static_cast<std::size_t>(nx_ * ny_), false)
        {
        }

        /// A grid whose cell is blocked when `blocked(centre)` is true.
        template <typename Fn>
        static OccupancyGrid Make(const Point2& min, const Point2& max, const double res, Fn&& blocked)
        {
            OccupancyGrid g(min, max, res);
            for(int i = 0; i < g.Size(); ++i)
                g.blocked_[static_cast<std::size_t>(i)] = blocked(g.Center(i));
            return g;
        }

        [[nodiscard]] int    Nx() const { return nx_; }
        [[nodiscard]] int    Ny() const { return ny_; }
        [[nodiscard]] int    Size() const { return nx_ * ny_; }
        [[nodiscard]] double Resolution() const { return res_; }
        [[nodiscard]] Point2 Min() const { return min_; }

        /// The cell that holds p, or kNone outside the grid.
        [[nodiscard]] int Cell(const Point2& p) const
        {
            const int ix = static_cast<int>(std::floor((p[0] - min_[0]) / res_));
            const int iy = static_cast<int>(std::floor((p[1] - min_[1]) / res_));
            return ix < 0 || iy < 0 || ix >= nx_ || iy >= ny_ ? kNone : ix + iy * nx_;
        }
        [[nodiscard]] Point2 Center(const int cell) const
        {
            return {min_[0] + (cell % nx_ + 0.5) * res_, min_[1] + (cell / nx_ + 0.5) * res_};
        }
        [[nodiscard]] bool Blocked(const int cell) const { return blocked_[static_cast<std::size_t>(cell)]; }
        void               SetBlocked(const int cell, const bool b) { blocked_[static_cast<std::size_t>(cell)] = b; }

        /// The 8 neighbours of a free cell that are free, with the step length.
        void FreeNeighbours(const int u, std::vector<std::pair<int, double>>& out) const
        {
            const int x = u % nx_, y = u / nx_;
            for(int dy = -1; dy <= 1; ++dy)
                for(int dx = -1; dx <= 1; ++dx)
                {
                    const int nx = x + dx, ny = y + dy;
                    if((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= nx_ || ny >= ny_)
                        continue;
                    const int v = nx + ny * nx_;
                    // A diagonal step may not cut the corner of a blocked cell.
                    if(Blocked(v) || (dx != 0 && dy != 0 && (Blocked(x + dx + y * nx_) || Blocked(x + ny * nx_))))
                        continue;
                    out.emplace_back(v, res_ * (dx != 0 && dy != 0 ? std::numbers::sqrt2 : 1.0));
                }
        }

    private:
        Point2            min_{0, 0};
        double            res_ = 1;
        int               nx_ = 0, ny_ = 0;
        std::vector<bool> blocked_;
    };

    /// The length of the shortest 8-connected path from each cell's centre to
    /// the centre of `goal`'s cell, through free cells; kInfinity where none.
    [[nodiscard]] inline std::vector<double> CostToGo(const OccupancyGrid& grid, const Point2& goal)
    {
        std::vector<double> d(static_cast<std::size_t>(grid.Size()), kInfinity);
        const int           g = grid.Cell(goal);
        if(g == kNone || grid.Blocked(g))
            return d;
        // Dijkstra with AStar: no goal vertex, zero heuristic (the graph is undirected).
        const auto tree = AStar<int>(
            g, LambdaGraph<int, std::function<void(const int&, std::vector<std::pair<int, double>>&)>,
                           std::function<bool(const int&)>, std::function<double(const int&)>>{
                   [&](const int& u, std::vector<std::pair<int, double>>& out) { grid.FreeNeighbours(u, out); },
                   [](const int&) { return false; }, [](const int&) { return 0.0; }});
        for(const auto& [cell, node] : tree.nodes)
            d[static_cast<std::size_t>(cell)] = node.g;
        return d;
    }
}
