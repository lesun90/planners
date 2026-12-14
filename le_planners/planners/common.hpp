#pragma once
// Glue shared by the planner adapters: roadmap / search construction from the
// planner's config, agents for team planners, and listener hooks.

#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/algo/occupancy_grid.hpp"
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
    /// Forwards the search tree of a planner whose edges are curves (Hybrid
    /// A*): new edges as their points, removed edges, better solutions.
    algo::PathTreeObserver PathEdges(PlannerContext& ctx, int robot);

    /// The scene as an occupancy grid of cells of side `res`: a cell is
    /// blocked when no point of it is farther than `radius` from every
    /// obstacle and wall, so that a robot's centre, which must stay `radius`
    /// away, cannot be in it. Planners use it for grid heuristics.
    algo::OccupancyGrid OccupancyFromScene(const Scene& scene, double res, double radius);

    /// The radius of the largest circle inside the robot's footprint (at
    /// heading 0) about the point `behind` its reference point: that point
    /// must stay that far from obstacles.
    double InscribedRadius(const Vehicle& vehicle, double behind = 0);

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

    /// One robot's solution, driven: BackwardLength and DirectionSwitches;
    /// with a goal pose (parking), FinalPositionError, FinalHeadingErrorDeg,
    /// InsideSpace (its footprint in the space) and Parked (inside, and
    /// within the tolerances). Finish adds them for every solved run.
    void DrivingMetrics(const PlanningProblem& p, const algo::TeamSolution& solution, algo::Metrics& m);

    /// Fills seconds/metrics/status and notifies the listeners. `extra` fills
    /// the planner's own fields (tracks, robot shapes) before they are notified.
    PlannerResult Finish(const std::string& name, PlanStatus status, algo::TeamSolution solution, PlanningProblem& p,
                         PlannerContext& ctx, std::chrono::steady_clock::time_point start,
                         const std::function<void(PlannerResult&)>& extra = {});
}
