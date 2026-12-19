// HSL-RRT* (le_planners/algo/hsl_rrt_star.hpp) for one car on a road: reads
// the config, shows the algorithm the obstacles that the car has seen, runs
// the planning cycles, and reports the path driven.
#include "le_planners/algo/hsl_rrt_star.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/hsl_rrt_star.pb.h"
#include "le_planners/robots/car.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace le_planners::planners
{
    namespace
    {
        /// The obstacles of a scene as the car sees them: each from the moment
        /// its near end is within `view` metres ahead, along the road.
        class Sight
        {
        public:
            Sight(const Scene& scene, const Vehicle& vehicle, const double view, const double cap)
                : vehicle_(vehicle), view_(view), cap_(cap)
            {
                for(const auto& poly : scene.obstacles)
                {
                    Item i{.poly = &poly, .center = poly.Centroid()};
                    for(const auto& v : poly.Vertices())
                    {
                        i.radius = std::max(i.radius, algo::PointDistance(i.center, v));
                        i.near_s = std::min(i.near_s, scene.road->line.Project(v).s);
                    }
                    items_.push_back(i);
                }
                for(const auto& poly : vehicle.Footprint({0, 0, 0}))
                    for(const auto& v : poly.Vertices())
                        radius_ = std::max(radius_, std::hypot(v[0], v[1]));
            }

            void Look(const double s)
            {
                for(auto& i : items_)
                    i.seen = i.seen || i.near_s <= s + view_;
            }

            /// Distance from the footprint at `c` to the closest obstacle
            /// seen; cap_ if none is closer than that.
            [[nodiscard]] double Clearance(const Cfg& c) const
            {
                double               d = cap_;
                std::vector<Polygon> footprint;  // made when an obstacle is near
                for(const auto& i : items_)
                {
                    if(!i.seen || algo::PointDistance(algo::XY(c), i.center) - i.radius - radius_ >= d)
                        continue;
                    if(footprint.empty())
                        footprint = vehicle_.Footprint(c);
                    for(const auto& poly : footprint)
                        d = std::min(d, geometry::PolygonDistance(poly, *i.poly));
                }
                return d;
            }

        private:
            struct Item
            {
                const Polygon* poly = nullptr;
                Point2         center{};
                double         radius = 0;
                double         near_s = algo::kInfinity;
                bool           seen   = false;
            };
            const Vehicle&    vehicle_;
            double            view_, cap_;
            double            radius_ = 0;
            std::vector<Item> items_;
        };
    }

    class HslRrtStarPlanner : public Planner
    {
    public:
        explicit HslRrtStarPlanner(const google::protobuf::Message& options)
        {
            const algo::HslRrtStarOptions o;
            config::HslRrtStarConfig      d;  // the defaults of the fields left unset
            d.set_range(o.range);
            d.set_goal_distance(o.goal_distance);
            d.set_drive(o.drive);
            d.set_view(35);
            d.set_cycle_iterations(o.cycle_iterations);
            d.set_cycle_seconds(o.cycle_seconds);
            d.set_max_stalls(o.max_stalls);
            d.set_use_history(o.use_history);
            d.set_neighbor_radius(o.neighbor_radius);
            d.set_lateral_variance(o.lateral_variance);
            d.set_goal_bias(o.goal_bias);
            d.set_min_edge(o.min_edge);
            d.set_turning_radius(1 / o.max_curvature);
            d.set_margin(o.margin);
            d.set_check_step(o.check_step);
            d.set_length_weight(o.w_length);
            d.set_smooth_weight(o.w_smooth);
            d.set_obstacle_weight(o.w_obstacle);
            d.set_lane_weight(o.w_lane);
            d.set_safe_distance(o.safe_distance);
            opt_ = ResolveOptions(options, d);
            if(!(opt_.drive() > 0 && opt_.drive() < opt_.goal_distance() && opt_.goal_distance() <= opt_.range()))
                throw ConfigError("hsl_rrt_star needs 0 < drive < goal_distance <= range");
            if(!(opt_.check_step() > 0 && opt_.min_edge() > 0 && opt_.turning_radius() > 0 && opt_.safe_distance() > 0))
                throw ConfigError("hsl_rrt_star: check_step, min_edge, turning_radius and safe_distance must be above 0");
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "hsl_rrt_star", /*exactly_one=*/true);
            if(!p.scene.road)
                throw ConfigError("hsl_rrt_star plans along a road: give it a scene { road { ... } }");
            WireMetrics(p, ctx);
            const auto start   = std::chrono::steady_clock::now();
            Vehicle&   vehicle = *p.vehicles[0];

            algo::HslRrtStarOptions o;
            o.range            = opt_.range();
            o.goal_distance    = opt_.goal_distance();
            o.drive            = opt_.drive();
            o.cycle_iterations = opt_.cycle_iterations();
            o.cycle_seconds    = opt_.cycle_seconds();
            o.max_stalls       = opt_.max_stalls();
            o.use_history      = opt_.use_history();
            o.neighbor_radius  = opt_.neighbor_radius();
            o.lateral_variance = opt_.lateral_variance();
            o.goal_bias        = opt_.goal_bias();
            o.min_edge         = opt_.min_edge();
            o.max_curvature    = 1 / opt_.turning_radius();
            o.margin           = opt_.margin();
            o.check_step       = opt_.check_step();
            o.w_length         = opt_.length_weight();
            o.w_smooth         = opt_.smooth_weight();
            o.w_obstacle       = opt_.obstacle_weight();
            o.w_lane           = opt_.lane_weight();
            o.safe_distance    = opt_.safe_distance();
            o.half_length = o.half_width = 0;
            for(const auto& poly : vehicle.Footprint({0, 0, 0}))
                for(const auto& v : poly.Vertices())
                {
                    o.half_length = std::max(o.half_length, std::abs(v[0]));
                    o.half_width  = std::max(o.half_width, std::abs(v[1]));
                }

            Sight            sight(p.scene, vehicle, opt_.view(), std::max(o.safe_distance, o.margin));
            algo::HslRrtStar planner(*p.scene.road,
                                     {.clearance = [&](const Cfg& c) { return sight.Clearance(c); },
                                      .look      = [&](const double s) { sight.Look(s); }},
                                     o);
            planner.observer = PathEdges(ctx, 0);
            PlanStatus status = planner.Run(ctx.termination, ctx.rng);

            algo::Trajectory traj;
            if(status == PlanStatus::kSolved)
            {
                traj = Trajectory(vehicle, planner.Driven());
                // Against every obstacle and the road's walls, not only those
                // the planner had seen.
                for(const auto& c : traj.cfgs)
                {
                    vehicle.SetStateFromCfg(c);
                    if(vehicle.IsStateValid())
                        continue;
                    LOG(ERROR) << "hsl_rrt_star: the path driven collides at (" << c[0] << ", " << c[1] << ")";
                    status = PlanStatus::kFailed;
                    break;
                }
            }
            const auto& s = planner.Stats();
            ctx.metrics.Set("Cycles", static_cast<double>(s.cycles));
            ctx.metrics.Set("StalledCycles", static_cast<double>(s.stalls));
            ctx.metrics.Set("HistoryKept", static_cast<double>(s.history_kept));
            ctx.metrics.Set("HistoryRejected", static_cast<double>(s.history_rejected));
            ctx.metrics.Set("Vertices", static_cast<double>(s.vertices));
            ctx.metrics.Set("Rewired", static_cast<double>(s.rewired));
            ctx.metrics.Set("CycleTimeMean", s.seconds_total / static_cast<double>(std::max(1L, s.cycles)));
            ctx.metrics.Set("CycleTimeMax", s.seconds_max);
            if(status == PlanStatus::kSolved)
            {
                ctx.metrics.Set("DrivenCost", s.driven_cost);
                ctx.metrics.Set("PathChange", s.MeanPathChange());
                double k = 0;
                for(const auto& pt : planner.Driven())
                    k = std::max(k, std::abs(pt.curvature));
                ctx.metrics.Set("MaxCurvature", k);
            }
            return Finish("hsl_rrt_star", status, OneRobot(std::move(traj)), p, ctx, start);
        }

    private:
        /// The path with full states, so "Play solution" turns the wheels: the
        /// steering angle from the curvature (curvature = tan(steer) /
        /// wheelbase), at the same 2 m/s everywhere. It is not a speed profile.
        static algo::Trajectory Trajectory(Vehicle& vehicle, const std::vector<algo::PathPoint>& path)
        {
            algo::Trajectory t;
            const auto*      car = dynamic_cast<const CarVehicle*>(&vehicle);
            for(const auto& pt : path)
            {
                vehicle.SetStateFromCfg(pt.cfg);
                State s = vehicle.GetState();
                if(car != nullptr && s.size() > CarVehicle::kSteer)
                {
                    const double wheelbase = car->GetParams().body_length - 2 * car->GetParams().wheel_radius;
                    s[CarVehicle::kVel]    = 2.0;
                    s[CarVehicle::kSteer]  = std::atan(pt.curvature * wheelbase);
                }
                t.cfgs.push_back(pt.cfg);
                t.states.push_back(std::move(s));
            }
            return t;
        }

        config::HslRrtStarConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::HslRrtStarPlanner, le_planners::config::HslRrtStarConfig, "hsl_rrt_star",
                    "HSL-RRT* for a car on a road: RRT* in road coordinates, each cycle starts from the last solution")
