// Cooperative multi-robot planner (ICAPS'17).
#include "le_planners/algo/cooperative_planner.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Cooperative multi-robot planner (ICAPS'17).
    class CoopPlanner : public Planner
    {
    public:
        explicit CoopPlanner(const google::protobuf::Any& options)
        {
            config::CoopPlannerOptions d;
            d.set_min_steps(20);
            d.set_max_steps(100);
            d.set_prob_select_nearest(0.9);
            d.set_select_penalty(0.8);
            d.set_robot_min_distance(4);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "coop", false);
            WireMetrics(p, ctx);
            const auto                        start = std::chrono::steady_clock::now();
            const auto                        rm    = BuildRoadmap(p, ctx, "prm");
            std::unique_ptr<MultiAgentSearch> search;
            auto                              agents = MakeAgents(p, rm);
            algo::CooperativePlanner<Vehicle> planner(agents, rm, BindSearch(p, rm, search),
                                                      {.min_steps           = opt_.min_steps(),
                                                       .max_steps           = opt_.max_steps(),
                                                       .prob_select_nearest = opt_.prob_select_nearest(),
                                                       .select_penalty      = opt_.select_penalty(),
                                                       .robot_min_dist      = opt_.robot_min_distance()});
            planner.metrics   = &ctx.metrics;
            planner.observer  = TeamEdges(ctx);
            const auto status = planner.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", planner.GetTree().Size());
            ctx.metrics.Set("Groups", static_cast<double>(planner.NumGroups()));
            return Finish("coop", status, planner.Solution(), p, ctx, start);
        }

    private:
        config::CoopPlannerOptions opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::CoopPlanner, "coop", "Cooperative multi-robot planner (ICAPS'17)")
