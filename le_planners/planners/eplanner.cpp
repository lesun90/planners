// Abstraction-guided expansion.
#include "le_planners/algo/region_guided_tree.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/eplanner.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Abstraction-guided expansion.
    class EPlanner : public Planner
    {
    public:
        explicit EPlanner(const google::protobuf::Message& options)
        {
            config::EPlannerConfig d;
            d.set_goal_bias(0.05);
            d.set_select_penalty(0.85);
            d.set_heuristic_exponent(8);
            d.set_prob_select_nearest(0.9);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "eplanner", true);
            WireMetrics(p, ctx);
            const auto start = std::chrono::steady_clock::now();
            const auto rm = BuildRoadmap(opt_.abstraction(), p, ctx, "prm");
            algo::RegionGuidedOptions o;
            o.extend              = ToExtend(opt_.extend());
            o.goal_bias           = opt_.goal_bias();
            o.select_penalty      = opt_.select_penalty();
            o.heuristic_exponent  = opt_.heuristic_exponent();
            o.prob_select_nearest = opt_.prob_select_nearest();
            const int goal_region = rm.Locate(p.scene.goals[0].Center());
            algo::RegionGuidedTree<Vehicle> planner(*p.vehicles[0], rm, rm.GoalIndexOfRegion(goal_region),
                                                    p.scene.goals[0], o);
            planner.observer  = TreeEdges(ctx, 0);
            const auto status = planner.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", planner.GetTree().Size());
            return Finish("eplanner", status, OneRobot(planner.Solution()), p, ctx, start);
        }

    private:
        config::EPlannerConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::EPlanner, le_planners::config::EPlannerConfig,
                    "eplanner", "Abstraction-guided tree expansion")
