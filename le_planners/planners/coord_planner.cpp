// Decoupled coordination along discrete paths.
#include "le_planners/algo/coordinated_planner.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/coord.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Decoupled coordination along discrete paths.
    class CoordPlanner : public Planner
    {
    public:
        explicit CoordPlanner(const google::protobuf::Message& options)
        {
            config::CoordConfig d;
            d.set_select_penalty(0.1);
            d.set_goal_tolerance(5);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "coord", false);
            WireMetrics(p, ctx);
            const auto                        start = std::chrono::steady_clock::now();
            const auto                        rm    = BuildRoadmap(opt_.abstraction(), p, ctx, "prm");
            std::unique_ptr<MultiAgentSearch> search;
            auto                              agents = MakeAgents(p, rm);
            algo::CoordinatedOptions          o;
            o.select_penalty = opt_.select_penalty();
            o.goal_tolerance = opt_.goal_tolerance();
            algo::CoordinatedPlanner<Vehicle> planner(agents, rm, BindSearch(opt_.search(), rm, search), o);
            planner.metrics = &ctx.metrics;
            if(!ctx.listeners.Empty())
            {
                // Each robot's tree in a round, one viewer iteration per extension;
                // the motion kept after each round as the best path.
                planner.hooks_for = [&ctx](const int robot)
                { return algo::FollowReservedHooks{TreeEdges(ctx, robot), [&ctx] { ctx.listeners.OnIteration(); }}; };
                planner.on_progress = [&ctx](const algo::TeamSolution& sol)
                {
                    for(std::size_t r = 0; r < sol.robots.size(); ++r)
                    {
                        std::vector<Point2> path;
                        for(const auto& c : sol.robots[r].cfgs)
                            path.push_back(algo::XY(c));
                        ctx.listeners.OnBestPath(static_cast<int>(r), path, sol.robots[r].Length());
                    }
                };
            }
            const auto status = planner.Run(ctx.termination, ctx.rng);
            return Finish("coord", status, planner.Solution(), p, ctx, start);
        }

    private:
        config::CoordConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::CoordPlanner, le_planners::config::CoordConfig,
                    "coord", "Decoupled coordination along multi-agent paths")
