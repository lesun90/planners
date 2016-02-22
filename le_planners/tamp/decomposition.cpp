#include "le_planners/tamp/decomposition.hpp"

#include "le_planners/algo/graph_search.hpp"
#include "le_planners/geometry/triangulation.hpp"

#include <glog/logging.h>

namespace le_planners::tamp
{
    namespace
    {
        constexpr double kMinAreaToAdd = 0.05;
    }

    Decomposition Decomposition::Build(const Problem& problem)
    {
        Decomposition d;
        auto&         regions = d.regions_;
        const auto    mn      = problem.grid.Min();
        const auto    mx      = problem.grid.Max();
        const int     nr      = static_cast<int>(problem.rooms.size());
        const int     nd      = static_cast<int>(problem.doors.size());
        auto          box     = [](const Box& b) { return Polygon::FromBox(b[0], b[1], b[2], b[3]); };

        std::vector<Polygon> holes;
        for(const auto& r : problem.rooms)
            holes.push_back(box(r.depot));
        for(const auto& dr : problem.doors)
            holes.push_back(box(dr.box));
        holes.insert(holes.end(), problem.obstacles.begin(), problem.obstacles.end());
        const auto tri = geometry::TriangulateWithHoles(Polygon::FromBox(mn[0], mn[1], mx[0], mx[1]), holes,
                                                        {.conforming_delaunay = false, .min_angle_deg = 20, .max_area = 10.0});
        for(int i = 0; i < nr; ++i)
            regions.push_back({box(problem.rooms[static_cast<std::size_t>(i)].depot), {}, RegionType::kDepot, i});
        for(int i = 0; i < nd; ++i)
            regions.push_back({box(problem.doors[static_cast<std::size_t>(i)].box), {}, RegionType::kDoor, i});
        const int nprops = nr + nd;
        for(auto& r : regions)
            r.center = r.shape.SomePointInside();
        int invalid = 0;
        for(int t = 0; t < static_cast<int>(tri.triangles.size()); ++t)
        {
            Region r;
            r.shape  = tri.TrianglePolygon(t);
            r.valid  = r.shape.Area() > kMinAreaToAdd;
            r.center = r.shape.SomePointInside();
            r.label  = problem.RoomOf(r.center);
            invalid += r.valid ? 0 : 1;
            regions.push_back(std::move(r));
        }
        for(int t = 0; t < static_cast<int>(tri.triangles.size()); ++t)
        {
            auto& r = regions[static_cast<std::size_t>(nprops + t)];
            if(!r.valid)
                continue;
            bool boundary = false;
            for(const int k : tri.neighbors[static_cast<std::size_t>(t)])
            {
                if(k < 0)
                    boundary = true;
                else if(regions[static_cast<std::size_t>(nprops + k)].valid)
                    r.neighbors.push_back(nprops + k);
            }
            if(boundary)  // touches a depot or door: connect to it
                for(int j = 0; j < nprops; ++j)
                    if(geometry::PolygonDistance(r.shape, regions[static_cast<std::size_t>(j)].shape) <= algo::kEpsilon)
                    {
                        r.neighbors.push_back(j);
                        regions[static_cast<std::size_t>(j)].neighbors.push_back(nprops + t);
                    }
        }
        int nedges = 0;
        for(auto& r : regions)
        {
            for(const int k : r.neighbors)
                r.weights.push_back(algo::PointDistance(r.center, regions[static_cast<std::size_t>(k)].center));
            nedges += static_cast<int>(r.neighbors.size());
        }
        d.locator_.grid = geometry::Grid2(128, 128, mn[0], mn[1], mx[0], mx[1]);
        d.locator_.cells.assign(static_cast<std::size_t>(d.locator_.grid.NumCells()), {});
        for(int i = 0; i < static_cast<int>(regions.size()); ++i)
        {
            d.shapes_.push_back(regions[static_cast<std::size_t>(i)].shape);
            d.locator_.AddToLocator(i, regions[static_cast<std::size_t>(i)].shape);
        }
        LOG(INFO) << "tamp decomposition: " << regions.size() << " regions (" << invalid << " invalid), " << nedges << " edges";
        return d;
    }

    int Decomposition::Locate(const Point2& p) const { return locator_.Locate(p, shapes_); }

    double Decomposition::PathCost(const int from, const Action& a, const Problem& problem) const
    {
        const int to_region = DepotRegion(a.to_room);
        auto out_edges = [&](const int u, std::vector<std::pair<int, double>>& out)
        {
            const auto& r = regions_[static_cast<std::size_t>(u)];
            for(std::size_t i = 0; i < r.neighbors.size(); ++i)
            {
                const auto& n = regions_[static_cast<std::size_t>(r.neighbors[i])];
                bool        accept;
                if(n.type == RegionType::kDoor)
                {
                    const auto& dr = problem.doors[static_cast<std::size_t>(n.label)];
                    accept = (dr.room1 == a.from_room && dr.room2 == a.to_room) || (dr.room2 == a.from_room && dr.room1 == a.to_room);
                }
                else
                    accept = n.label == a.from_room || n.label == a.to_room;
                if(accept)
                    out.emplace_back(r.neighbors[i], r.weights[i]);
            }
        };
        auto is_goal   = [&](const int k) { return k == to_region; };
        auto heuristic = [&](const int u)
        {
            return algo::PointDistance(regions_[static_cast<std::size_t>(u)].center,
                                       regions_[static_cast<std::size_t>(to_region)].center);
        };
        const auto graph = algo::LambdaGraph<int, decltype(out_edges), decltype(is_goal), decltype(heuristic)>{out_edges, is_goal, heuristic};
        const auto tree  = algo::AStar<int>(from, graph);
        return tree.found ? tree.CostTo(tree.goal) : algo::kInfinity;
    }
}
