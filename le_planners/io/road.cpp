// Roads (le_planners/proto/road.proto) to a Scene.
#include "le_planners/io/road.hpp"

#include "le_planners/core/config.hpp"
#include "le_planners/io/loaders.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <string>
#include <vector>

namespace le_planners::io
{
    namespace
    {
        constexpr double kDeg = std::numbers::pi / 180;

        /// A lane's centre and width, in l.
        struct Lane
        {
            double center = 0;
            double width  = 0;
        };

        Polygon RoundPolygon(const Point2& c, const double radius)
        {
            constexpr int       kSides = 12;
            const double        rad    = radius / std::cos(std::numbers::pi / kSides);
            std::vector<Point2> v;
            for(int i = 0; i < kSides; ++i)
            {
                const double a = 2 * std::numbers::pi * i / kSides;
                v.push_back({c[0] + rad * std::cos(a), c[1] + rad * std::sin(a)});
            }
            return Polygon(std::move(v));
        }
    }

    Scene LoadRoadScene(const config::RoadScene& src, const PathResolver& paths)
    {
        const std::string  file = paths.Resolve(src.road_file());
        config::RoadLayout layout;
        LoadTextProto(file, layout);

        // The lanes, from right to left, with l = 0 at the reference lane's centre.
        std::map<std::string, Lane> lanes;
        std::vector<double>         lines{0};  // the painted lines, from right to left
        for(const auto& l : layout.lanes())
        {
            if(l.width() <= 0)
                throw ConfigError(file + ": lane '" + l.name() + "' needs a width");
            lanes[l.name()] = {lines.back() + 0.5 * l.width(), l.width()};
            lines.push_back(lines.back() + l.width());
        }
        const auto lane = [&](const std::string& name) -> const Lane&
        {
            const auto it = lanes.find(name);
            if(it == lanes.end())
                throw ConfigError(file + ": no lane named '" + name + "'");
            return it->second;
        };
        const double zero = lane(layout.reference_lane()).center;
        for(auto& [name, l] : lanes)
            l.center -= zero;
        for(double& l : lines)
            l -= zero;

        std::vector<algo::ReferenceLine::Segment> segments;
        for(const auto& s : layout.segments())
            segments.push_back({s.length(), s.end_curvature()});

        algo::Road road;
        road.line  = algo::ReferenceLine({layout.start().x(), layout.start().y(), layout.start().theta_deg() * kDeg}, segments);
        road.right = lines.front();
        road.left  = lines.back();
        if(road.line.Empty())
            throw ConfigError(file + ": the road needs segments with a length");
        const double length = road.line.Length();
        const auto   at     = [&](const double s, const double l) { return road.line.ToCartesian({.s = s, .l = l}).cfg; };

        Scene  scene;
        scene.name = src.road_file();
        Point2 lo{std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
        Point2 hi{-lo[0], -lo[1]};

        // The painted lines: solid at the edges, dashed between the lanes
        // (3 m, with 4 m between them). Walls just outside the edges.
        const int n = static_cast<int>(std::ceil(length));
        for(std::size_t i = 0; i < lines.size(); ++i)
        {
            const bool edge = i == 0 || i + 1 == lines.size();
            if(!edge)
            {
                for(double s = 0; s < length; s += 7)
                    scene.markings.push_back({algo::XY(at(s, lines[i])), algo::XY(at(std::min(length, s + 1.5), lines[i])),
                                              algo::XY(at(std::min(length, s + 3), lines[i]))});
                continue;
            }
            std::vector<Point2> line;
            for(int k = 0; k <= n; ++k)
            {
                line.push_back(algo::XY(at(length * k / n, lines[i])));
                for(std::size_t d = 0; d < 2; ++d)
                {
                    lo[d] = std::min(lo[d], line.back()[d]);
                    hi[d] = std::max(hi[d], line.back()[d]);
                }
            }
            scene.markings.push_back(std::move(line));
            const double out = lines[i] + (i == 0 ? -0.2 : 0.2);
            for(int k = 0; k < n; k += 2)
            {
                const double a = length * k / n, b = length * std::min(k + 2, n) / n;
                Polygon      wall({algo::XY(at(a, lines[i])), algo::XY(at(b, lines[i])), algo::XY(at(b, out)), algo::XY(at(a, out))});
                wall.MakeCCW();
                scene.walls.push_back(std::move(wall));
            }
        }
        constexpr double kBorder = 3;
        scene.grid = geometry::Grid2(std::max(1, static_cast<int>((hi[0] - lo[0] + 2 * kBorder) / 0.5)),
                                     std::max(1, static_cast<int>((hi[1] - lo[1] + 2 * kBorder) / 0.5)), lo[0] - kBorder,
                                     lo[1] - kBorder, hi[0] + kBorder, hi[1] + kBorder);
        scene.AddOuterWalls(0.5);

        for(const auto& o : layout.objects())
        {
            if(o.s() < 0 || o.s() > length)
                throw ConfigError(file + ": an object is at s = " + std::to_string(o.s()) + ", off the road's " +
                                  std::to_string(length) + " m");
            Cfg c = at(o.s(), lane(o.lane()).center + o.offset());
            c[2] += o.turn_deg() * kDeg;
            const bool   car = o.kind().empty() || o.kind() == "car";
            const double hl  = 0.5 * (o.has_length() ? o.length() : 4.0);
            const double hw  = 0.5 * (o.has_width() ? o.width() : 1.8);
            if(car)
            {
                scene.parked.push_back(c);
                scene.parked_obstacle.push_back(scene.obstacles.size());
            }
            scene.obstacles.push_back(!car && o.has_radius() ? RoundPolygon(algo::XY(c), o.radius())
                                                             : Polygon::FromBox(-hl, -hw, hl, hw).Transformed(c));
            scene.obstacle_kinds.push_back(car ? "parked_car" : o.kind());
        }

        // The query.
        road.start      = {.s = src.start().s(), .l = lane(src.start().lane()).center};
        road.target_l   = lane(src.target_lane()).center;
        road.lane_width = lane(src.target_lane()).width;
        road.stop       = src.has_stop();
        road.goal_s     = road.stop ? src.stop().s() : src.goal_s();
        if(!(road.start.s >= 0 && road.goal_s > road.start.s && road.goal_s <= length))
            throw ConfigError("the road query needs 0 <= start.s < the goal's s <= " + std::to_string(length) +
                              ", the road's length");
        if(road.stop)
        {
            const auto&  st = src.stop();
            const Lane&  in = lane(st.lane());
            const double r = in.center - 0.5 * in.width, l = in.center + 0.5 * in.width;
            road.stop_l    = in.center;
            algo::GoalPose goal;
            goal.pose   = at(st.s(), in.center);
            goal.region = {algo::XY(at(st.gap_start(), r)), algo::XY(at(st.gap_end(), r)), algo::XY(at(st.gap_end(), l)),
                           algo::XY(at(st.gap_start(), l))};
            scene.goal_poses.push_back(goal);
            scene.goals.push_back({goal.pose[0], goal.pose[1], goal.position_tol});
        }
        else
        {
            const Cfg g = at(road.goal_s, road.target_l);
            scene.goals.push_back({g[0], g[1], 0.5 * road.lane_width});
        }
        scene.starts.push_back(at(road.start.s, road.start.l));
        scene.road = std::move(road);

        LOG(INFO) << "road " << file << ": " << length << " m, " << layout.lanes_size() << " lanes, "
                  << layout.objects_size() << " cars and obstacles";
        return scene;
    }
}
