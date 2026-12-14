#pragma once
// The framework-level planner interface. Every planner (single robot, team,
// task-and-motion) takes the same PlanningProblem and returns a PlannerResult.

#include "le_planners/algo/anytime.hpp"
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/roadmap.hpp"
#include "le_planners/algo/team.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/types.hpp"
#include "le_planners/core/config.hpp"
#include "le_planners/core/registry.hpp"
#include "le_planners/proto/run_config.pb.h"
#include "le_planners/robots/vehicle.hpp"
#include "le_planners/scene/scene.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <functional>
#include <string>
#include <vector>

namespace le_planners
{
    using algo::PlanStatus;

    [[nodiscard]] std::string ToString(PlanStatus s);

    /// Something that moves along with the robots in a solution (e.g. an object
    /// carried in task-and-motion planning).
    struct Track
    {
        std::string          name;
        std::vector<Cfg>     cfgs;     // one per solution step
        std::vector<Polygon> shape;    // local frame
        /// Display only (not in the fingerprint): the solid's height, and the
        /// height of its base at each step (above 0 while it is carried).
        double              height = 1.0;
        std::vector<double> lift;
    };

    struct PlannerResult
    {
        std::string            planner;
        PlanStatus             status = PlanStatus::kNotSolved;
        algo::TeamSolution     solution;  // one trajectory per robot
        algo::MultiAgentPaths  discrete_paths;  // discrete planners
        std::vector<Track>     tracks;
        /// Display only (not in the fingerprint): how each robot that has no
        /// Vehicle (TAMP) looks in a state of its trajectory. Robots with a
        /// Vehicle are drawn from Vehicle::VisualParts.
        std::vector<std::function<std::vector<VisualPart>(const State&)>> robot_looks;
        double                 seconds = 0;
        algo::Metrics          metrics;
        /// Anytime planners: the best cost each time it improved. Empty for a
        /// planner that stops at its first solution (le_demo then writes one
        /// point: the run's time and path length).
        std::vector<algo::CostPoint> cost_trace;
    };

    /// 64-bit FNV-1a hash of everything a run produced: status, every robot's
    /// states and configurations (exact bit patterns), discrete paths and
    /// tracks. Two runs with the same fingerprint produced identical results;
    /// le_demo prints it so runs can be compared (scripts/check_reproducible.sh).
    [[nodiscard]] std::uint64_t Fingerprint(const PlannerResult& r);

    /// Observer of a run (Rerun visualisation, logging, statistics).
    class PlannerListener
    {
    public:
        virtual ~PlannerListener() = default;
        virtual void OnScene(const Scene&, const std::vector<Vehicle*>&) {}
        /// A planner iteration starts (every planner: Termination::on_tick).
        virtual void OnIteration() {}
        virtual void OnRoadmap(const algo::Roadmap&, const std::string& /*kind*/) {}
        /// A new tree edge for robot `robot` (single-robot: 0).
        virtual void OnTreeEdge(int /*robot*/, const Point2& /*from*/, const Point2& /*to*/) {}
        /// A tree edge that is a curve (Hybrid A*, Dubins or Reeds-Shepp
        /// edges): its points, from the parent to the child. Listeners that
        /// draw only segments get the chord.
        virtual void OnTreeEdgePath(int robot, const std::vector<Point2>& points)
        {
            if(points.size() >= 2)
                OnTreeEdge(robot, points.front(), points.back());
        }
        /// A tree edge that is gone (rewiring: the vertex at `to` has a new parent).
        virtual void OnTreeEdgeRemoved(int /*robot*/, const Point2& /*from*/, const Point2& /*to*/) {}
        /// Anytime planners: the best path so far of robot `robot`, and its cost.
        virtual void OnBestPath(int /*robot*/, const std::vector<Point2>& /*path*/, double /*cost*/) {}
        virtual void OnDiscretePaths(const algo::Roadmap&, const algo::MultiAgentPaths&) {}
        virtual void OnProgress(double /*seconds*/, const algo::Metrics&) {}
        virtual void OnFinish(const PlannerResult&, const std::vector<Vehicle*>&) {}
    };

    /// Fan-out to several listeners. Empty() lets planners skip work when
    /// nobody listens (logging costs nothing when visualisation is off).
    class ListenerSet : public PlannerListener
    {
    public:
        void Add(PlannerListener* l) { listeners_.push_back(l); }
        [[nodiscard]] bool Empty() const { return listeners_.empty(); }

        void OnScene(const Scene& s, const std::vector<Vehicle*>& v) override { for(auto* l : listeners_) l->OnScene(s, v); }
        void OnIteration() override { for(auto* l : listeners_) l->OnIteration(); }
        void OnRoadmap(const algo::Roadmap& r, const std::string& k) override { for(auto* l : listeners_) l->OnRoadmap(r, k); }
        void OnTreeEdge(int r, const Point2& a, const Point2& b) override { for(auto* l : listeners_) l->OnTreeEdge(r, a, b); }
        void OnTreeEdgePath(int r, const std::vector<Point2>& p) override { for(auto* l : listeners_) l->OnTreeEdgePath(r, p); }
        void OnTreeEdgeRemoved(int r, const Point2& a, const Point2& b) override { for(auto* l : listeners_) l->OnTreeEdgeRemoved(r, a, b); }
        void OnBestPath(int r, const std::vector<Point2>& p, double c) override { for(auto* l : listeners_) l->OnBestPath(r, p, c); }
        void OnDiscretePaths(const algo::Roadmap& r, const algo::MultiAgentPaths& p) override { for(auto* l : listeners_) l->OnDiscretePaths(r, p); }
        void OnProgress(double s, const algo::Metrics& m) override { for(auto* l : listeners_) l->OnProgress(s, m); }
        void OnFinish(const PlannerResult& r, const std::vector<Vehicle*>& v) override { for(auto* l : listeners_) l->OnFinish(r, v); }

    private:
        std::vector<PlannerListener*> listeners_;
    };

    /// Everything a planner needs. Built by le_demo from a RunConfig.
    struct PlanningProblem
    {
        Scene                                  scene;
        std::vector<std::unique_ptr<Vehicle>>  vehicles;  // one per robot, at its start state
        config::RunConfig                      config;
        /// Resolves config-relative data paths (set by the app; identity by default).
        std::function<std::string(const std::string&)> resolve_path = [](const std::string& s) { return s; };

        [[nodiscard]] std::vector<Vehicle*> VehiclePointers() const
        {
            std::vector<Vehicle*> v;
            for(const auto& p : vehicles)
                v.push_back(p.get());
            return v;
        }
    };

    struct PlannerContext
    {
        algo::Rng         rng{1};
        algo::Termination termination;
        algo::Metrics     metrics;
        ListenerSet       listeners;
        /// Optional: seconds the run has been paused so far (le_demo's control
        /// bar). A planner's reported time leaves them out.
        std::function<double()> paused_seconds;
    };

    class Planner
    {
    public:
        virtual ~Planner() = default;
        [[nodiscard]] virtual PlannerResult Solve(PlanningProblem& problem, PlannerContext& ctx) = 0;
    };

    /// Factory signature: (the planner's config message, a member of RunConfig.planner).
    using PlannerRegistry = Registry<Planner, const google::protobuf::Message&>;
}

#define LE_REGISTER_PLANNER(Class, Options, name, description) \
    LE_REGISTER_IN(::le_planners::PlannerRegistry, Class, Options, name, description)
