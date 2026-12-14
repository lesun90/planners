// Parking lots (le_planners/proto/parking.proto) to a Scene.
#include "le_planners/io/parking.hpp"

#include "le_planners/core/config.hpp"
#include "le_planners/io/loaders.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <set>

namespace le_planners::io
{
    namespace
    {
        constexpr double kDeg = std::numbers::pi / 180;

        Point2 Add(const Point2& a, const Point2& b, const double s = 1) { return {a[0] + s * b[0], a[1] + s * b[1]}; }

        /// A box of `length` x `width` centred on c, its length along c's heading.
        Polygon CarBox(const Cfg& c, const double length, const double width)
        {
            return Polygon::FromBox(-0.5 * length, -0.5 * width, 0.5 * length, 0.5 * width).Transformed(c);
        }

        /// A regular polygon around a round obstacle (12 sides, outside the circle).
        Polygon RoundPolygon(const config::Round& r)
        {
            constexpr int       kSides = 12;
            const double        rad    = r.radius() / std::cos(std::numbers::pi / kSides);
            std::vector<Point2> v;
            for(int i = 0; i < kSides; ++i)
            {
                const double a = 2 * std::numbers::pi * i / kSides;
                v.push_back({r.center().x() + rad * std::cos(a), r.center().y() + rad * std::sin(a)});
            }
            return Polygon(std::move(v));
        }
    }

    std::vector<ParkingSpace> ParkingSpaces(const config::ParkingLot& lot)
    {
        std::vector<ParkingSpace> spaces;
        for(const auto& row : lot.rows())
        {
            const double into = row.into_deg() * kDeg;
            const Point2 f{std::cos(into), std::sin(into)};  // into the spaces
            const Point2 r{f[1], -f[0]};                     // along the row (to the right of f)
            const std::set<int> free(row.free().begin(), row.free().end());
            for(int k = 1; k <= row.count(); ++k)
            {
                ParkingSpace s;
                s.name           = row.name() + std::to_string(k);
                const Point2 a   = Add({row.entry().x(), row.entry().y()}, r, (k - 1) * row.width());
                const Point2 b   = Add(a, r, row.width());
                s.corners        = {a, b, Add(b, f, row.depth()), Add(a, f, row.depth())};
                const Point2 mid = Add(Add(a, r, 0.5 * row.width()), f, 0.5 * row.depth());
                s.nose_in        = {mid[0], mid[1], row.parallel() ? into - 0.5 * std::numbers::pi : into};
                s.parallel       = row.parallel();
                s.free           = free.contains(k);
                spaces.push_back(std::move(s));
            }
        }
        return spaces;
    }

    Scene LoadParkingScene(const config::ParkingScene& src, const PathResolver& paths, const std::uint64_t seed)
    {
        const std::string  file = paths.Resolve(src.lot_file());
        config::ParkingLot lot;
        LoadTextProto(file, lot);

        Scene        scene;
        const double minx = lot.min().x(), miny = lot.min().y(), maxx = lot.max().x(), maxy = lot.max().y();
        if(!(maxx > minx && maxy > miny))
            throw ConfigError(file + ": `max` must be above `min`");
        // Point location only: about 0.5 m cells.
        scene.grid = geometry::Grid2(std::max(1, static_cast<int>((maxx - minx) / 0.5)),
                                     std::max(1, static_cast<int>((maxy - miny) / 0.5)), minx, miny, maxx, maxy);
        scene.AddOuterWalls(0.5);
        scene.name = src.lot_file();

        const double car_length = lot.has_parked_car_length() ? lot.parked_car_length() : 4.0;
        const double car_width  = lot.has_parked_car_width() ? lot.parked_car_width() : 1.8;

        // Spaces: lines, names, parked cars.
        const auto          spaces = ParkingSpaces(lot);
        const ParkingSpace* target = nullptr;
        for(const auto& s : spaces)
        {
            // The lines: the two sides and the back, not the aisle side
            // (c[0] -> c[1]). The name: near the aisle, inside the space.
            const auto& c = s.corners;
            scene.markings.push_back({c[1], c[2], c[3], c[0]});
            scene.labels.push_back({{0.5 * (c[0][0] + c[1][0]) + 0.15 * (c[3][0] - c[0][0]),
                                     0.5 * (c[0][1] + c[1][1]) + 0.15 * (c[3][1] - c[0][1])},
                                    s.name});
            if(s.name == src.space())
                target = &s;
            if(!s.free)
            {
                // Parked cars alternate nose in and nose out.
                Cfg car = s.nose_in;
                if(!s.parallel && (scene.parked.size() % 3 == 1))
                    car[2] += std::numbers::pi;
                scene.parked.push_back(car);
                scene.parked_obstacle.push_back(scene.obstacles.size());
                scene.obstacles.push_back(CarBox(car, car_length, car_width));
                scene.obstacle_kinds.push_back("parked_car");
            }
        }
        if(target == nullptr)
            throw ConfigError(file + ": no space named '" + src.space() + "'");
        if(!target->free)
            throw ConfigError(file + ": space " + src.space() + " holds a parked car; give a free one");
        const bool parallel_maneuver = src.maneuver() == config::PARALLEL;
        if(parallel_maneuver != target->parallel)
            throw ConfigError("space " + src.space() + " is " + (target->parallel ? "parallel" : "perpendicular") +
                              ": use maneuver " + (target->parallel ? "PARALLEL" : "NOSE_IN or REVERSE_IN"));

        for(const auto& o : lot.obstacles())
        {
            if(o.has_box())
                scene.obstacles.push_back(
                    Polygon::FromBox(o.box().min().x(), o.box().min().y(), o.box().max().x(), o.box().max().y()));
            else if(o.has_round())
                scene.obstacles.push_back(RoundPolygon(o.round()));
            else if(o.has_polygon())
            {
                std::vector<Point2> v;
                for(const auto& p : o.polygon().points())
                    v.push_back({p.x(), p.y()});
                Polygon poly(std::move(v));
                poly.MakeCCW();
                scene.obstacles.push_back(std::move(poly));
            }
            else
                throw ConfigError(file + ": an obstacle needs a box, round or polygon");
            scene.obstacle_kinds.push_back(o.kind().empty() ? "obstacle" : o.kind());
        }

        const config::Pose& st = src.has_start() ? src.start() : lot.entrance();
        Cfg                 start{st.x(), st.y(), st.theta_deg() * kDeg};
        if(src.start_jitter_m() > 0 || src.start_jitter_deg() > 0)
        {
            std::mt19937_64                        rng(seed);
            std::uniform_real_distribution<double> u(-1.0, 1.0);
            start[0] += src.start_jitter_m() * u(rng);
            start[1] += src.start_jitter_m() * u(rng);
            start[2] += src.start_jitter_deg() * kDeg * u(rng);
        }
        scene.starts.push_back(start);

        algo::GoalPose goal;
        goal.pose = target->nose_in;
        if(src.maneuver() == config::REVERSE_IN)
            goal.pose[2] += std::numbers::pi;
        goal.pose[2]      = algo::AngleNormalize(goal.pose[2], -std::numbers::pi);
        goal.position_tol = src.has_position_tolerance() ? src.position_tolerance() : 0.3;
        goal.heading_tol  = (src.has_heading_tolerance_deg() ? src.heading_tolerance_deg() : 5.0) * kDeg;
        goal.region       = target->corners;
        scene.goal_poses.push_back(goal);
        scene.goals.push_back({goal.pose[0], goal.pose[1], goal.position_tol});

        LOG(INFO) << "parking lot " << file << ": " << spaces.size() << " spaces, " << scene.parked.size()
                  << " parked cars, " << lot.obstacles_size() << " obstacles; park in " << src.space();
        return scene;
    }
}
