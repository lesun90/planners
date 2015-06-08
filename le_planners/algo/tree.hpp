#pragma once
// Kinodynamic search tree, trajectories, and the shared extension step.
// Standard library only.

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/types.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <algorithm>
#include <functional>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    enum class PlanStatus
    {
        kSolved,
        kNotSolved,     // termination reached first
        kInvalidStart,  // start state in collision
        kFailed,        // planner cannot make progress (e.g. no group left)
    };

    struct TreeVertex
    {
        State  state;
        Cfg    cfg{};
        int    parent = kNone;
        int    time   = 0;   // depth (number of simulation steps from the root)
        int    region = kNone;
        double g_cost = 0;
    };

    struct Tree
    {
        std::vector<TreeVertex> vertices;

        [[nodiscard]] int Size() const { return static_cast<int>(vertices.size()); }
        [[nodiscard]] const TreeVertex& operator[](const int i) const { return vertices[static_cast<std::size_t>(i)]; }
        [[nodiscard]] TreeVertex&       operator[](const int i) { return vertices[static_cast<std::size_t>(i)]; }

        /// Vertex ids root -> ... -> vid.
        [[nodiscard]] std::vector<int> PathTo(int vid) const
        {
            std::vector<int> path;
            while(vid >= 0)
            {
                path.push_back(vid);
                vid = vertices[static_cast<std::size_t>(vid)].parent;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }
        [[nodiscard]] double PathCost(const std::vector<int>& path) const
        {
            double c = 0;
            for(std::size_t i = 1; i < path.size(); ++i)
                c += PointDistance(XY(vertices[static_cast<std::size_t>(path[i - 1])].cfg),
                                   XY(vertices[static_cast<std::size_t>(path[i])].cfg));
            return c;
        }
    };

    /// Trajectory = sequence of states and their configurations.
    struct Trajectory
    {
        std::vector<State> states;
        std::vector<Cfg>   cfgs;

        [[nodiscard]] bool Empty() const { return cfgs.empty(); }
        [[nodiscard]] double Length() const
        {
            double c = 0;
            for(std::size_t i = 1; i < cfgs.size(); ++i)
                c += PointDistance(XY(cfgs[i - 1]), XY(cfgs[i]));
            return c;
        }
    };

    [[nodiscard]] inline Trajectory ExtractTrajectory(const Tree& tree, const int vid)
    {
        Trajectory t;
        for(const int i : tree.PathTo(vid))
        {
            t.states.push_back(tree[i].state);
            t.cfgs.push_back(tree[i].cfg);
        }
        return t;
    }

    /// Hooks a caller can use to observe a tree planner (e.g. for visualisation).
    struct TreeObserver
    {
        std::function<void(const Tree&, int vid)> on_vertex_added;
    };

    struct ExtendParams
    {
        int    min_steps  = 20;
        int    max_steps  = 100;
        double prob_steer = 1.0;  // otherwise apply one random control
        double reach_tol  = 5;    // stop when within this distance of the target
    };

    /// One tree extension: `add(parent)` records the
    /// vehicle's current state as a child of `parent` and returns the new id or
    /// kNone (rejected); `stop()` is checked every step (e.g. solved).
    template <Vehicle V, typename AddFn, typename StopFn>
    int ExtendFrom(V& vehicle, const Tree& tree, const int vid, const Point2& target, const ExtendParams& p, Rng& rng,
                   AddFn&& add, StopFn&& stop)
    {
        const bool steer    = UniformReal(rng) < p.prob_steer;
        const int  nr_steps = static_cast<int>(UniformInt(rng, p.min_steps, p.max_steps));
        int        parent   = vid;
        vehicle.SetState(tree[vid].state);
        if(steer)
            vehicle.StartSteerToPosition(rng);
        else
            vehicle.SampleControl(rng);
        int i = 0;
        for(; i < nr_steps && !stop(); ++i)
        {
            if(steer)
                vehicle.SteerToPosition(target, rng);
            vehicle.SimulateOneStep(rng);
            if(!vehicle.IsStateValid())
                return i;
            const int vnew = add(parent);
            if(vnew == kNone)
                return i;
            if(steer && HasReachedPosition(vehicle, target, p.reach_tol))
                return i;
            parent = vnew;
        }
        return i;
    }
}
