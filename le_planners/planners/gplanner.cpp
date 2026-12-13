// Unlabelled planning: any robot may take any goal.
#include "le_planners/algo/unlabeled_planner.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/gplanner.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Unlabelled planning: any robot may take any goal.
    class GPlanner : public Planner
    {
    public:
        explicit GPlanner(const google::protobuf::Message& options)
        {
            config::GPlannerConfig d;
            d.set_select_penalty(0.8);
            d.set_robot_min_distance(4);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "gplanner", false);
            WireMetrics(p, ctx);
            const auto                        start = std::chrono::steady_clock::now();
            const auto                        rm    = BuildRoadmap(opt_.abstraction(), p, ctx, "prm");
            std::unique_ptr<MultiAgentSearch> search;
            auto                              agents = MakeAgents(p, rm);
            algo::UnlabeledOptions            o;
            o.select_penalty = opt_.select_penalty();
            o.robot_min_dist = opt_.robot_min_distance();
            algo::UnlabeledPlanner<Vehicle> planner(agents, rm, BindSearch(opt_.search(), rm, search), o);
            planner.metrics   = &ctx.metrics;
            planner.observer  = TeamEdges(ctx);
            const auto status = planner.Run(ctx.termination, ctx.rng);
            return Finish("gplanner", status, planner.Solution(), p, ctx, start);
        }

    private:
        config::GPlannerConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::GPlanner, le_planners::config::GPlannerConfig,
                    "gplanner", "Unlabelled multi-robot planner (experimental)")
