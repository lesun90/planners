// Composite-space RRT baseline.
#include "le_planners/algo/centralized_planner.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/centralized.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Composite-space RRT baseline.
    class CentralizedPlanner : public Planner
    {
    public:
        explicit CentralizedPlanner(const google::protobuf::Message& options)
        {
            config::CentralizedConfig d;
            d.set_min_steps(20);
            d.set_max_steps(100);
            d.set_robot_min_distance(5);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "centralized", false);
            WireMetrics(p, ctx);
            const auto start  = std::chrono::steady_clock::now();
            const auto rm     = BuildRoadmap(opt_.abstraction(), p, ctx, "tri");
            auto       agents = MakeAgents(p, rm);
            algo::CentralizedPlanner<Vehicle> planner(
                agents, {.min_steps = opt_.min_steps(), .max_steps = opt_.max_steps(), .robot_min_dist = opt_.robot_min_distance()});
            planner.metrics   = &ctx.metrics;
            planner.observer  = TeamEdges(ctx);
            const auto status = planner.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", planner.GetTree().Size());
            return Finish("centralized", status, planner.Solution(), p, ctx, start);
        }

    private:
        config::CentralizedConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::CentralizedPlanner, le_planners::config::CentralizedConfig,
                    "centralized", "Composite-space RRT baseline")
