// Discrete multi-agent paths only, no dynamics.
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Discrete multi-agent paths only, no dynamics.
    class DiscretePlanner : public Planner
    {
    public:
        explicit DiscretePlanner(const google::protobuf::Any& options) { (void)ResolveOptions(options, config::DiscreteOptions{}); }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "discrete", false);
            const auto                        start = std::chrono::steady_clock::now();
            const auto                        rm    = BuildRoadmap(p, ctx, "prm");
            std::unique_ptr<MultiAgentSearch> search;
            const auto                        fn = BindSearch(p, rm, search);
            algo::MultiAgentQuery             q;
            for(std::size_t r = 0; r < p.vehicles.size(); ++r)
            {
                q.inits.push_back(rm.Locate(algo::XY(p.scene.starts[r])));
                q.goals.push_back(rm.Locate(p.scene.goals[r].Center()));
            }
            algo::MultiAgentPaths paths;
            {
                algo::ScopedTimer t(&ctx.metrics, "FindPathTime");
                paths = fn(q, ctx.rng);
            }
            const bool solved = algo::IsSolved(paths, q);
            LOG(INFO) << "discrete search " << (solved ? "solved" : "not solved");
            if(!ctx.listeners.Empty())
                ctx.listeners.OnDiscretePaths(rm, paths);
            // Region centres as a (kinematic) trajectory per robot, for display.
            algo::TeamSolution sol;
            for(const auto& path : paths)
            {
                algo::Trajectory t;
                for(const int region : path)
                {
                    const auto c = rm.regions[static_cast<std::size_t>(region)].center;
                    t.cfgs.push_back({c[0], c[1], 0});
                    t.states.push_back({c[0], c[1], 0, 0, 0});
                }
                sol.robots.push_back(std::move(t));
            }
            algo::PadToSameLength(sol);
            auto r           = Finish("discrete", solved ? PlanStatus::kSolved : PlanStatus::kNotSolved, std::move(sol), p, ctx, start);
            r.discrete_paths = std::move(paths);
            return r;
        }
    };
}

LE_REGISTER_PLANNER(le_planners::planners::DiscretePlanner, "discrete", "Discrete multi-agent paths on the roadmap only")
