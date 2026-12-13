#pragma once
// Glue shared by the planner adapters: roadmap / search construction from the
// planner's config, agents for team planners, and listener hooks.

#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/team.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/planning/planner.hpp"
#include "le_planners/planning/search.hpp"
#include "le_planners/proto/abstraction.pb.h"
#include "le_planners/proto/common.pb.h"
#include "le_planners/proto/search.pb.h"

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace le_planners::planners
{
    using Agents = std::vector<algo::RobotAgent<Vehicle>>;

    /// Roadmap of the abstraction selected in `config` (or `default_type`), with goal data.
    algo::Roadmap BuildRoadmap(const config::AbstractionConfig& config, const PlanningProblem& p, PlannerContext& ctx,
                               const std::string& default_type);

    /// Multi-agent search selected in `config` (default "coop_astar").
    algo::MultiAgentSearchFn BindSearch(const config::SearchConfig& config, const algo::Roadmap& roadmap,
                                        std::unique_ptr<MultiAgentSearch>& holder);

    /// One RobotAgent per vehicle (goal = scene goal of that robot).
    Agents MakeAgents(PlanningProblem& p, const algo::Roadmap& roadmap, const algo::AgentOptions& opt = {});

    /// Forwards the tree of robot `robot` to the listeners: new edges, edges
    /// that rewiring moves, and better solutions.
    algo::TreeObserver TreeEdges(PlannerContext& ctx, int robot);
    /// Forwards new composite vertices (one edge per robot) to the listeners.
    algo::TeamObserver TeamEdges(PlannerContext& ctx);

    /// ExtendOptions message -> algo::ExtendParams (unset fields keep `defaults`).
    algo::ExtendParams ToExtend(const config::ExtendOptions& o, algo::ExtendParams defaults = {});

    /// Throws ConfigError unless the scene has robots (exactly one if `exactly_one`).
    void RequireRobots(const PlanningProblem& p, const std::string& planner, bool exactly_one);

    /// Single-robot trajectory as a team solution.
    algo::TeamSolution OneRobot(algo::Trajectory t);

    /// Points every vehicle's metrics sink at the context's metrics.
    void WireMetrics(PlanningProblem& p, PlannerContext& ctx);

    /// Fills seconds/metrics/status and notifies the listeners. `extra` fills
    /// the planner's own fields (tracks, robot shapes) before they are notified.
    PlannerResult Finish(const std::string& name, PlanStatus status, algo::TeamSolution solution, PlanningProblem& p,
                         PlannerContext& ctx, std::chrono::steady_clock::time_point start,
                         const std::function<void(PlannerResult&)>& extra = {});
}
