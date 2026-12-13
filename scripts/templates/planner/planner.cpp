// The framework adapter of {{Name}} (le_planners/algo/{{name}}.hpp): reads
// the config, runs the algorithm on the scene's robot, reports the result.
// Made by `./le new planner {{name}}`.
#include "le_planners/algo/{{name}}.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/{{name}}.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    class {{Name}}Planner : public Planner
    {
    public:
        explicit {{Name}}Planner(const google::protobuf::Message& options)
        {
            config::{{Name}}Config defaults;  // the defaults of the fields left unset
            defaults.set_goal_bias(0.05);
            opt_ = ResolveOptions(options, defaults);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "{{name}}", /*exactly_one=*/true);
            WireMetrics(p, ctx);
            const auto            start = std::chrono::steady_clock::now();
            algo::{{Name}}<Vehicle> planner(*p.vehicles[0], p.scene.goals[0],
                                           {.extend = ToExtend(opt_.extend()), .goal_bias = opt_.goal_bias()});
            planner.observer  = TreeEdges(ctx, 0);  // the tree, its changes and the best path, to the viewer
            const auto status = planner.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", planner.GetTree().Size());
            return Finish("{{name}}", status, OneRobot(planner.Solution()), p, ctx, start,
                          [&](PlannerResult& r) { r.cost_trace = planner.Trace().Points(); });
        }

    private:
        config::{{Name}}Config opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::{{Name}}Planner, le_planners::config::{{Name}}Config, "{{name}}",
                    "{{Name}} (made by ./le new planner)")
