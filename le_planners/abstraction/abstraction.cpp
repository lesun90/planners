#include "le_planners/abstraction/abstraction.hpp"

#include <glog/logging.h>

namespace le_planners
{
    algo::Roadmap BuildRoadmapForScene(Abstraction& abstraction, const Scene& scene, algo::Rng& rng,
                                       algo::Metrics* metrics, std::vector<int>* goal_regions)
    {
        algo::Roadmap rm;
        {
            algo::ScopedTimer t(metrics, "TimePreprocess");
            rm = abstraction.Build(scene, rng, metrics);
        }
        std::vector<int> goals;
        for(const auto& g : scene.goals)
            goals.push_back(rm.Locate(g.Center()));
        for(std::size_t i = 0; i < goals.size(); ++i)
            if(goals[i] < 0)
                throw ConfigError("goal " + std::to_string(i) + " is outside the " + abstraction.TypeName() + " roadmap");
        rm.ComputeGoalData(goals);
        LOG(INFO) << abstraction.TypeName() << " roadmap: " << rm.NumRegions() << " regions, " << goals.size()
                  << " goals";
        if(goal_regions)
            *goal_regions = goals;
        return rm;
    }

    TriDecomposition TriDecomposition::Build(const Scene& scene, const geometry::TriangulationOptions& opt,
                                             const double min_valid_area)
    {
        TriDecomposition d;
        const auto mn  = scene.Min();
        const auto mx  = scene.Max();
        const auto tri = geometry::TriangulateWithHoles(Polygon::FromBox(mn[0], mn[1], mx[0], mx[1]), scene.obstacles, opt);
        for(int t = 0; t < static_cast<int>(tri.triangles.size()); ++t)
        {
            d.triangles.push_back(tri.TrianglePolygon(t));
            d.valid.push_back(d.triangles.back().Area() > min_valid_area);
        }
        d.neighbors = tri.neighbors;
        const auto dims = scene.grid.Dims();
        d.grid  = geometry::Grid2(dims[0], dims[1], mn[0], mn[1], mx[0], mx[1]);
        d.cells.assign(static_cast<std::size_t>(d.grid.NumCells()), {});
        for(int t = 0; t < static_cast<int>(d.triangles.size()); ++t)
            d.AddToLocator(t, d.triangles[static_cast<std::size_t>(t)]);
        return d;
    }

    void TriDecomposition::AddToLocator(const int id, const Polygon& poly)
    {
        std::vector<int> inside, intersect;
        grid.OccupiedCells(poly, inside, intersect);
        for(const int c : inside)
            cells[static_cast<std::size_t>(c)].inside = id;
        for(const int c : intersect)
            cells[static_cast<std::size_t>(c)].intersect.push_back(id);
    }

    int TriDecomposition::Locate(const Point2& p, const std::vector<Polygon>& polys) const
    {
        const auto& cell = cells[static_cast<std::size_t>(grid.CellId(p))];
        if(cell.inside >= 0)
            return cell.inside;
        for(const int id : cell.intersect)
            if(polys[static_cast<std::size_t>(id)].Contains(p))
                return id;
        return algo::kNone;
    }
}
