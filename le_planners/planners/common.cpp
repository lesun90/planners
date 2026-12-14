#include "le_planners/planners/common.hpp"

#include "le_planners/algo/geometry2d.hpp"

#include <cmath>
#include <limits>
#include <numbers>

#include <glog/logging.h>

namespace le_planners::planners
{
    algo::Roadmap BuildRoadmap(const config::AbstractionConfig& config, const PlanningProblem& p, PlannerContext& ctx,
                               const std::string& default_type)
    {
        const auto sel = Selected(config, default_type);
        auto       abs = AbstractionRegistry::Instance().Create(sel.name, *sel.options);
        auto       rm  = BuildRoadmapForScene(*abs, p.scene, ctx.rng, &ctx.metrics);
        if(!ctx.listeners.Empty())
            ctx.listeners.OnRoadmap(rm, sel.name);
        return rm;
    }

    algo::MultiAgentSearchFn BindSearch(const config::SearchConfig& config, const algo::Roadmap& roadmap,
                                        std::unique_ptr<MultiAgentSearch>& holder)
    {
        const auto sel = Selected(config, "coop_astar");
        holder         = SearchRegistry::Instance().Create(sel.name, *sel.options);
        LOG(INFO) << "multi-agent search: " << sel.name;
        return holder->Bind(roadmap);
    }

    Agents MakeAgents(PlanningProblem& p, const algo::Roadmap& roadmap, const algo::AgentOptions& opt)
    {
        Agents agents;
        agents.reserve(p.vehicles.size());
        for(std::size_t r = 0; r < p.vehicles.size(); ++r)
            agents.emplace_back(*p.vehicles[r], roadmap, static_cast<int>(r), p.scene.goals[r], opt);
        return agents;
    }

    algo::TreeObserver TreeEdges(PlannerContext& ctx, const int robot)
    {
        algo::TreeObserver obs;
        if(ctx.listeners.Empty())
            return obs;  // nothing to do: no per-vertex work at all
        obs.on_vertex_added = [&ctx, robot](const algo::Tree& t, const int vid)
        {
            const int parent = t[vid].parent;
            if(parent >= 0)
                ctx.listeners.OnTreeEdge(robot, algo::XY(t[parent].cfg), algo::XY(t[vid].cfg));
        };
        obs.on_vertex_reparented = [&ctx, robot](const algo::Tree& t, const int vid, const int old_parent)
        {
            if(old_parent >= 0)
                ctx.listeners.OnTreeEdgeRemoved(robot, algo::XY(t[old_parent].cfg), algo::XY(t[vid].cfg));
            ctx.listeners.OnTreeEdge(robot, algo::XY(t[t[vid].parent].cfg), algo::XY(t[vid].cfg));
        };
        obs.on_solution_improved = [&ctx, robot](const algo::Tree& t, const int vid, const double cost)
        {
            std::vector<Point2> path;
            for(const int i : t.PathTo(vid))
                path.push_back(algo::XY(t[i].cfg));
            ctx.listeners.OnBestPath(robot, path, cost);
        };
        return obs;
    }

    algo::PathTreeObserver PathEdges(PlannerContext& ctx, const int robot)
    {
        algo::PathTreeObserver obs;
        if(ctx.listeners.Empty())
            return obs;
        obs.on_edge_added = [&ctx, robot](const std::vector<Point2>& edge) { ctx.listeners.OnTreeEdgePath(robot, edge); };
        obs.on_edge_removed = [&ctx, robot](const Point2& from, const Point2& to)
        { ctx.listeners.OnTreeEdgeRemoved(robot, from, to); };
        obs.on_solution_improved = [&ctx, robot](const std::vector<Point2>& path, const double cost)
        { ctx.listeners.OnBestPath(robot, path, cost); };
        return obs;
    }

    algo::OccupancyGrid OccupancyFromScene(const Scene& scene, const double res, const double radius)
    {
        // A point of the cell is at most half a diagonal from its centre.
        const double clear = radius - 0.5 * res * std::numbers::sqrt2;
        return algo::OccupancyGrid::Make(scene.Min(), scene.Max(), res,
                                         [&](const Point2& c)
                                         {
                                             if(clear <= 0)
                                                 return false;
                                             const double e = 1e-3;
                                             const Polygon dot({{c[0] - e, c[1] - e}, {c[0] + e, c[1] - e}, {c[0], c[1] + e}});
                                             return scene.Collides(dot) || scene.Distance(dot) < clear - e;
                                         });
    }

    double InscribedRadius(const Vehicle& vehicle, const double behind)
    {
        double r = std::numeric_limits<double>::infinity();
        for(const auto& poly : vehicle.Footprint({behind, 0, 0}))
        {
            const auto bb = poly.BoundingBox();
            r = std::min({r, -bb.min[0], -bb.min[1], bb.max[0], bb.max[1]});
        }
        return std::isfinite(r) ? std::max(0.0, r) : 0.0;
    }

    algo::TeamObserver TeamEdges(PlannerContext& ctx)
    {
        algo::TeamObserver obs;
        if(ctx.listeners.Empty())
            return obs;
        obs.on_vertex_added = [&ctx](const algo::TeamTree& t, const int vid)
        {
            const int parent = t[vid].parent;
            if(parent < 0)
                return;
            for(std::size_t r = 0; r < t[vid].cfgs.size(); ++r)
                ctx.listeners.OnTreeEdge(static_cast<int>(r), algo::XY(t[parent].cfgs[r]), algo::XY(t[vid].cfgs[r]));
        };
        return obs;
    }

    void DrivingMetrics(const PlanningProblem& p, const algo::TeamSolution& solution, algo::Metrics& m)
    {
        if(solution.robots.size() != 1 || solution.robots[0].cfgs.size() < 2)
            return;
        // Backward when the step goes against the heading.
        const auto& cfgs = solution.robots[0].cfgs;
        double      backward = 0;
        int         switches = 0, gear = 0;
        for(std::size_t i = 1; i < cfgs.size(); ++i)
        {
            const double dx = cfgs[i][0] - cfgs[i - 1][0], dy = cfgs[i][1] - cfgs[i - 1][1];
            const double along = dx * std::cos(cfgs[i - 1][2]) + dy * std::sin(cfgs[i - 1][2]);
            if(std::abs(along) < 1e-6)
                continue;
            const int g = along > 0 ? 1 : -1;
            if(g < 0)
                backward += std::hypot(dx, dy);
            switches += gear != 0 && g != gear;
            gear = g;
        }
        m.Set("BackwardLength", backward);
        m.Set("DirectionSwitches", switches);
        // Parking: how far from the goal pose it ends, and whether the
        // robot's footprint is inside the space.
        if(p.scene.goal_poses.empty() || p.vehicles.empty())
            return;
        const auto& goal = p.scene.goal_poses[0];
        const Cfg&  end  = cfgs.back();
        m.Set("FinalPositionError", algo::PointDistance(algo::XY(end), algo::XY(goal.pose)));
        const double heading = std::abs(algo::AngleNormalize(end[2] - goal.pose[2], -std::numbers::pi));
        m.Set("FinalHeadingErrorDeg", heading * 180 / std::numbers::pi);
        if(goal.region.empty())
            return;
        bool inside = true;
        for(const auto& poly : p.vehicles[0]->Footprint(end))
            for(const auto& v : poly.Vertices())
                inside = inside && algo::InsideConvex(v, goal.region, 1e-6);
        m.Set("InsideSpace", inside ? 1 : 0);
        // Parked: inside the space, and within the goal's tolerances.
        m.Set("Parked", inside && heading <= goal.heading_tol + 1e-9 &&
                                algo::PointDistance(algo::XY(end), algo::XY(goal.pose)) <= goal.position_tol + 1e-9
                            ? 1
                            : 0);
    }

    PlannerResult Finish(const std::string& name, const PlanStatus status, algo::TeamSolution solution,
                         PlanningProblem& p, PlannerContext& ctx, const std::chrono::steady_clock::time_point start,
                         const std::function<void(PlannerResult&)>& extra)
    {
        PlannerResult r;
        r.planner  = name;
        r.status   = status;
        r.solution = std::move(solution);
        r.seconds  = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() -
                    (ctx.paused_seconds ? ctx.paused_seconds() : 0);
        ctx.metrics.Set("TotalRunTime", r.seconds);
        ctx.metrics.Set("NrRobots", static_cast<double>(p.vehicles.size()));
        if(status == PlanStatus::kSolved)
        {
            ctx.metrics.Set("AvgPathLength", r.solution.AveragePathLength());
            DrivingMetrics(p, r.solution, ctx.metrics);
        }
        r.metrics = ctx.metrics;
        if(extra)
            extra(r);
        if(!ctx.listeners.Empty())
            ctx.listeners.OnFinish(r, p.VehiclePointers());
        return r;
    }

    algo::ExtendParams ToExtend(const config::ExtendOptions& o, algo::ExtendParams d)
    {
        if(o.has_min_steps())
            d.min_steps = o.min_steps();
        if(o.has_max_steps())
            d.max_steps = o.max_steps();
        if(o.has_prob_steer())
            d.prob_steer = o.prob_steer();
        if(o.has_reach_tolerance())
            d.reach_tol = o.reach_tolerance();
        return d;
    }

    void RequireRobots(const PlanningProblem& p, const std::string& planner, const bool exactly_one)
    {
        if(p.vehicles.empty())
            throw ConfigError(planner + ": the scene has no robots");
        if(exactly_one && p.vehicles.size() != 1)
            throw ConfigError(planner + " plans for exactly one robot (scene has " + std::to_string(p.vehicles.size()) + ")");
    }

    algo::TeamSolution OneRobot(algo::Trajectory t)
    {
        algo::TeamSolution s;
        s.robots.push_back(std::move(t));
        return s;
    }

    void WireMetrics(PlanningProblem& p, PlannerContext& ctx)
    {
        for(auto& v : p.vehicles)
            v->metrics = &ctx.metrics;
    }
}
