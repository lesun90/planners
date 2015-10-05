// Abstraction-guided expansion.
#include "le_planners/algo/region_guided_tree.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Abstraction-guided expansion.
    class EPlanner : public Planner
    {
    public:
        explicit EPlanner(const google::protobuf::Any& options)
        {
            config::EPlannerOptions d;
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
            const auto rm = BuildRoadmap(p, ctx, "prm");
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
        config::EPlannerOptions opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::EPlanner, "eplanner", "Abstraction-guided tree expansion")
