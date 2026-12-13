// Kinodynamic RRT.
#include "le_planners/algo/rrt.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/rrt.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Kinodynamic RRT.
    class RrtPlanner : public Planner
    {
    public:
        explicit RrtPlanner(const google::protobuf::Message& options)
        {
            config::RrtConfig d;
            d.set_goal_bias(0.05);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "rrt", true);
            WireMetrics(p, ctx);
            const auto start = std::chrono::steady_clock::now();
            algo::Rrt<Vehicle> rrt(*p.vehicles[0], p.scene.goals[0],
                                   {.extend    = ToExtend(opt_.extend()),
                                    .goal_bias = opt_.goal_bias(),
                                    .nn        = {.backend = opt_.nearest_neighbors() == config::NN_LINEAR
                                                                 ? algo::NnBackend::kLinear
                                                                 : algo::NnBackend::kGnat}});
            rrt.observer      = TreeEdges(ctx, 0);
            const auto status = rrt.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", rrt.GetTree().Size());
            return Finish("rrt", status, OneRobot(rrt.Solution()), p, ctx, start);
        }

    private:
        config::RrtConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::RrtPlanner, le_planners::config::RrtConfig,
                    "rrt", "Kinodynamic RRT with PID steering")
