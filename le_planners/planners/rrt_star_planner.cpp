// RRT*: k-nearest, anytime, with a straight-line, Dubins or Reeds-Shepp connector.
#include "le_planners/algo/reeds_shepp.hpp"
#include "le_planners/algo/rrt_star.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/rrt_star.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    class RrtStarPlanner : public Planner
    {
    public:
        explicit RrtStarPlanner(const google::protobuf::Message& options)
        {
            config::RrtStarConfig d;
            d.set_max_step(5);
            d.set_goal_bias(0.05);
            d.set_rewire_factor(1);
            d.set_check_step(0.25);
            d.set_stop_at_first_solution(false);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "rrt_star", true);
            WireMetrics(p, ctx);
            const auto start = std::chrono::steady_clock::now();
            const auto sel   = Selected(opt_.connector(), "straight_line");
            LOG(INFO) << "rrt_star: connector " << sel.name;
            if(sel.name == "dubins")
            {
                const auto& o = static_cast<const config::DubinsConnectorConfig&>(*sel.options);
                return Plan(algo::DubinsConnector(o.has_turning_radius() ? o.turning_radius() : 3.0), p, ctx, start);
            }
            if(sel.name == "reeds_shepp")
            {
                const auto& o = static_cast<const config::ReedsSheppConnectorConfig&>(*sel.options);
                return Plan(algo::ReedsSheppConnector(o.has_turning_radius() ? o.turning_radius() : 3.0), p, ctx, start);
            }
            return Plan(algo::StraightLineConnector{}, p, ctx, start);
        }

    private:
        template <algo::Connector C>
        PlannerResult Plan(C connector, PlanningProblem& p, PlannerContext& ctx,
                           const std::chrono::steady_clock::time_point start)
        {
            algo::RrtStar<Vehicle, C> rrt(*p.vehicles[0], std::move(connector), p.scene.goals[0],
                                          {.max_step               = opt_.max_step(),
                                           .goal_bias              = opt_.goal_bias(),
                                           .rewire_factor          = opt_.rewire_factor(),
                                           .check_step             = opt_.check_step(),
                                           .stop_at_first_solution = opt_.stop_at_first_solution(),
                                           .nn = {.backend = opt_.nearest_neighbors() == config::NN_LINEAR
                                                                 ? algo::NnBackend::kLinear
                                                                 : algo::NnBackend::kGnat}});
            rrt.observer      = TreeEdges(ctx, 0);
            const auto status = rrt.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", rrt.GetTree().Size());
            ctx.metrics.Set("Rewired", static_cast<double>(rrt.Rewired()));
            if(rrt.Solved())
                ctx.metrics.Set("BestCost", rrt.BestCost());
            return Finish("rrt_star", status, OneRobot(rrt.Solution()), p, ctx, start,
                          [&](PlannerResult& r) { r.cost_trace = rrt.Trace().Points(); });
        }

        config::RrtStarConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::RrtStarPlanner, le_planners::config::RrtStarConfig,
                    "rrt_star", "RRT* (anytime): straight-line, Dubins or Reeds-Shepp connector")
