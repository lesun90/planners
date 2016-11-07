// Prioritised planning with the guided tree.
#include "le_planners/algo/priority_planner.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Prioritised planning with the guided tree.
    class PriorityPlanner : public Planner
    {
    public:
        explicit PriorityPlanner(const google::protobuf::Any& options)
        {
            config::PriorityOptions d;
            d.set_reserve_clearance(4);
            d.set_goal_clearance(5);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "priority", false);
            WireMetrics(p, ctx);
            const auto            start  = std::chrono::steady_clock::now();
            const auto            rm     = BuildRoadmap(p, ctx, "prm");
            auto                  agents = MakeAgents(p, rm);
            algo::PriorityOptions o;
            o.reserve_clearance = opt_.reserve_clearance();
            o.goal_clearance    = opt_.goal_clearance();
            algo::PriorityPlanner<Vehicle> planner(agents, rm, o);
            planner.metrics   = &ctx.metrics;
            const auto status = planner.Run(ctx.termination, ctx.rng);
            return Finish("priority", status, planner.Solution(), p, ctx, start);
        }

    private:
        config::PriorityOptions opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::PriorityPlanner, "priority", "Prioritised planning with the guided tree")
