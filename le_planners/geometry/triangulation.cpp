#include "le_planners/geometry/triangulation.hpp"

#include "third_party/triangle/triangle.hpp"

namespace le_planners::geometry
{
    Polygon Triangulation::TrianglePolygon(const int t) const
    {
        const auto& tri = triangles[static_cast<std::size_t>(t)];
        Polygon     p({vertices[static_cast<std::size_t>(tri[0])], vertices[static_cast<std::size_t>(tri[1])],
                       vertices[static_cast<std::size_t>(tri[2])]});
        p.MakeCCW();
        return p;
    }

    Triangulation TriangulateWithHoles(const Polygon& outer, const std::vector<Polygon>& holes,
                                       const TriangulationOptions& opt)
    {
        le_tp::TriangulationInput in;
        in.conforming_delaunay = opt.conforming_delaunay;
        in.min_angle_deg       = opt.min_angle_deg;
        in.max_area            = opt.max_area;
        in.want_neighbors      = true;
        auto add = [&in](const Polygon& p)
        {
            for(const auto& v : p.Vertices())
            {
                in.vertices.push_back(v[0]);
                in.vertices.push_back(v[1]);
            }
            in.vertices_per_contour.push_back(static_cast<int>(p.Size()));
        };
        add(outer);
        for(const auto& h : holes)
        {
            add(h);
            const auto p = h.SomePointInside();
            in.points_inside_holes.push_back(p[0]);
            in.points_inside_holes.push_back(p[1]);
        }
        const auto out = le_tp::TriangulatePolygonWithHoles(in);

        Triangulation t;
        for(std::size_t i = 0; i + 1 < out.vertices.size(); i += 2)
            t.vertices.push_back({out.vertices[i], out.vertices[i + 1]});
        for(std::size_t i = 0; i + 2 < out.triangles.size(); i += 3)
            t.triangles.push_back({out.triangles[i], out.triangles[i + 1], out.triangles[i + 2]});
        for(std::size_t i = 0; i + 2 < out.neighbors.size(); i += 3)
            t.neighbors.push_back({out.neighbors[i], out.neighbors[i + 1], out.neighbors[i + 2]});
        if(t.neighbors.size() != t.triangles.size())
            t.neighbors.assign(t.triangles.size(), {-1, -1, -1});
        return t;
    }
}
