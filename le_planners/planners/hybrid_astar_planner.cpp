// Hybrid A* (le_planners/algo/hybrid_astar.hpp) for one car-like robot: reads
// the config, builds the grid of the heuristic and the goal pose from the
// scene, runs the search, and reports the path with the car's speed and
// steering in each state.
#include "le_planners/algo/geometry2d.hpp"
#include "le_planners/algo/hybrid_astar.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/hybrid_astar.pb.h"
#include "le_planners/robots/car.hpp"

#include <glog/logging.h>

#include <cmath>
#include <numbers>

namespace le_planners::planners
{
    class HybridAstarPlanner : public Planner
    {
    public:
        explicit HybridAstarPlanner(const google::protobuf::Message& options)
        {
            config::HybridAstarConfig d;  // the defaults of the fields left unset
            d.set_turning_radius(4);
            d.set_steer_samples(5);
            d.set_step(1.5);
            d.set_reverse(true);
            d.set_xy_resolution(0.5);
            d.set_heading_bins(72);
            d.set_reverse_cost(1.5);
            d.set_switch_cost(3);
            d.set_steer_cost(0.2);
            d.set_steer_change_cost(0.5);
            d.set_weight(1);
            d.set_reeds_shepp_heuristic(true);
            d.set_grid_heuristic(true);
            d.set_grid_resolution(0.5);
            d.set_analytic_expansion(true);
            d.set_analytic_every(10);
            d.set_analytic_radius(10);
            d.set_check_step(0.25);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "hybrid_astar", /*exactly_one=*/true);
            WireMetrics(p, ctx);
            const auto start   = std::chrono::steady_clock::now();
            Vehicle&   vehicle = *p.vehicles[0];

            // The goal: a pose (parking lots), or else the goal disc, any heading.
            algo::GoalPose goal;
            if(!p.scene.goal_poses.empty())
                goal = p.scene.goal_poses[0];
            else
            {
                const auto& d     = p.scene.goals[0];
                goal.pose         = {d.x, d.y, 0};
                goal.position_tol = d.radius;
                goal.heading_tol  = std::numbers::pi;
            }

            algo::HybridAStarOptions o;
            o.xy_resolution            = opt_.xy_resolution();
            o.heading_bins             = opt_.heading_bins();
            o.cost                     = {.reverse        = opt_.reverse_cost(),
                                          .switch_gear    = opt_.switch_cost(),
                                          .steer          = opt_.steer_cost(),
                                          .steer_change   = opt_.steer_change_cost(),
                                          .turning_radius = opt_.turning_radius()};
            o.weight                   = opt_.weight();
            o.reverse                  = opt_.reverse();
            o.reeds_shepp_heuristic    = opt_.reeds_shepp_heuristic();
            o.grid_heuristic           = opt_.grid_heuristic();
            o.analytic_expansion       = opt_.analytic_expansion();
            o.analytic_every           = opt_.analytic_every();
            o.analytic_radius          = opt_.analytic_radius();
            o.check_step               = opt_.check_step();
            // A car turns about its rear axle, wheel_radius in front of its back.
            const auto* car = dynamic_cast<const CarVehicle*>(&vehicle);
            o.pivot_offset  = opt_.has_pivot_offset() ? opt_.pivot_offset()
                              : car != nullptr ? 0.5 * car->GetParams().body_length - car->GetParams().wheel_radius
                                               : 0.0;
            const algo::KinematicCarPrimitives prims{.turning_radius = opt_.turning_radius(),
                                                     .steer_samples  = opt_.steer_samples(),
                                                     .length         = opt_.step(),
                                                     .reverse        = opt_.reverse()};

            algo::OccupancyGrid grid;
            if(o.grid_heuristic)
            {
                algo::ScopedTimer t(&ctx.metrics, "GridTime");
                grid = OccupancyFromScene(p.scene, opt_.grid_resolution(), InscribedRadius(vehicle));
            }
            // The footprint's corners inside the goal region (a convex space).
            // (Finish reports the final errors and InsideSpace for every planner.)
            const auto inside = [&vehicle, &goal](const Cfg& c)
            {
                for(const auto& poly : vehicle.Footprint(c))
                    for(const auto& v : poly.Vertices())
                        if(!algo::InsideConvex(v, goal.region, 1e-6))
                            return false;
                return true;
            };

            vehicle.SetStateFromCfg(p.scene.starts[0]);
            algo::HybridAStar<Vehicle> planner(vehicle, goal, prims, o, o.grid_heuristic ? &grid : nullptr, inside);
            planner.observer  = PathEdges(ctx, 0);
            // The search's clock starts now: its times leave out the grid.
            const double setup = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            PlanStatus   status = PlanStatus::kNotSolved;
            {
                algo::ScopedTimer t(&ctx.metrics, "SearchTime");
                status = planner.Run(ctx.termination);
            }

            ctx.metrics.Set("Expansions", static_cast<double>(planner.Expansions()));
            ctx.metrics.Set("Nodes", planner.GetSearch().Size());
            ctx.metrics.Set("AnalyticTries", static_cast<double>(planner.AnalyticTries()));
            ctx.metrics.Set("CollisionChecks", static_cast<double>(planner.CollisionChecks()));
            algo::Trajectory traj;
            if(planner.Solved())
            {
                traj = Trajectory(vehicle, planner);
                ctx.metrics.Set("Cost", planner.Cost());
            }
            return Finish("hybrid_astar", status, OneRobot(std::move(traj)), p, ctx, start,
                          [&](PlannerResult& r)
                          {
                              // Times since the planner started, grid included, as for every planner.
                              r.cost_trace = planner.Trace().Points();
                              for(auto& pt : r.cost_trace)
                                  pt.seconds += setup;
                          });
        }

    private:
        /// The path, with full states. For the car: speed +-2 m/s by the
        /// gear, and the steering angle of each arc (curvature = tan(steer) /
        /// wheelbase, robots/car.cpp), so "Play solution" turns the wheels.
        static algo::Trajectory Trajectory(Vehicle& vehicle, const algo::HybridAStar<Vehicle>& planner)
        {
            algo::Trajectory t;
            const auto*      car = dynamic_cast<const CarVehicle*>(&vehicle);
            const auto&      cfgs = planner.SolutionCfgs();
            for(std::size_t i = 0; i < cfgs.size(); ++i)
            {
                vehicle.SetStateFromCfg(cfgs[i]);
                State s = vehicle.GetState();
                if(car != nullptr && s.size() > CarVehicle::kSteer)
                {
                    const auto&  m         = planner.SolutionMotions()[i];
                    const double wheelbase = car->GetParams().body_length - 2 * car->GetParams().wheel_radius;
                    s[CarVehicle::kVel]    = 2.0 * m.gear;
                    s[CarVehicle::kSteer]  = std::atan(m.curvature * wheelbase);
                }
                t.cfgs.push_back(cfgs[i]);
                t.states.push_back(std::move(s));
            }
            return t;
        }

        config::HybridAstarConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::HybridAstarPlanner, le_planners::config::HybridAstarConfig, "hybrid_astar",
                    "Hybrid A* for a car: arcs forward and backward, Reeds-Shepp shot to a goal pose (parking)")
