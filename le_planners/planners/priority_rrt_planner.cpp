// Prioritised planning with RRT.
#include "le_planners/algo/priority_rrt_planner.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Prioritised planning with RRT.
    class PriorityRrtPlanner : public Planner
    {
    public:
        explicit PriorityRrtPlanner(const google::protobuf::Any& options)
        {
            config::PriorityRrtOptions d;
            d.set_reserve_clearance(5);
            d.set_goal_clearance(5);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "priority_rrt", false);
            WireMetrics(p, ctx);
            const auto               start  = std::chrono::steady_clock::now();
            const auto               rm     = BuildRoadmap(p, ctx, "tri");
            auto                     agents = MakeAgents(p, rm);
            algo::PriorityRrtOptions o;
            o.reserve_clearance = opt_.reserve_clearance();
            o.goal_clearance    = opt_.goal_clearance();
            o.nn.backend = opt_.nearest_neighbors() == config::NN_LINEAR ? algo::NnBackend::kLinear : algo::NnBackend::kGnat;
            algo::PriorityRrtPlanner<Vehicle> planner(agents, o);
            planner.metrics   = &ctx.metrics;
            const auto status = planner.Run(ctx.termination, ctx.rng);
            return Finish("priority_rrt", status, planner.Solution(), p, ctx, start);
        }

    private:
        config::PriorityRrtOptions opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::PriorityRrtPlanner, "priority_rrt", "Prioritised planning with RRT")
