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
        double g_cost = 0;    // cost-to-come, for planners that keep one (RRT*, region-guided tree)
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
    /// Every hook is optional; planners call only those that apply to them.
    struct TreeObserver
    {
        std::function<void(const Tree&, int vid)> on_vertex_added;
        /// `vid` moved from `old_parent` to its new parent, tree[vid].parent (rewiring).
        std::function<void(const Tree&, int vid, int old_parent)> on_vertex_reparented;
        /// A better solution was found: the path root -> `vid`, of cost `cost`.
        std::function<void(const Tree&, int vid, double cost)> on_solution_improved;
    };

    /// Hooks for planners whose edges are curves and whose search tree is not
    /// a Tree: Hybrid A* (hybrid_astar.hpp), state lattices. planners/common.hpp's
    /// PathEdges connects them to the viewer.
    struct PathTreeObserver
    {
        /// A new edge, as its points from the parent to the child.
        std::function<void(const std::vector<Point2>& edge)> on_edge_added;
        /// The edge that ended at `to` is gone (the cell got a cheaper pose).
        std::function<void(const Point2& from, const Point2& to)> on_edge_removed;
        /// A (better) solution: its path and cost.
        std::function<void(const std::vector<Point2>& path, double cost)> on_solution_improved;
    };

    /// Child lists of a Tree, for planners that change parents (RRT*). Kept
    /// apart from Tree so that trees which only grow pay nothing for them.
    class TreeChildren
    {
    public:
        /// Records `child` (a new vertex, or one that moves) under `parent`.
        void Add(const int parent, const int child)
        {
            Grow(std::max(parent, child));
            if(parent >= 0)
                children_[static_cast<std::size_t>(parent)].push_back(child);
        }
        void Remove(const int parent, const int child)
        {
            if(parent < 0)
                return;
            auto& c = children_[static_cast<std::size_t>(parent)];
            c.erase(std::find(c.begin(), c.end(), child));
        }
        [[nodiscard]] const std::vector<int>& Of(const int vid) const
        {
            static const std::vector<int> kEmpty;
            return static_cast<std::size_t>(vid) < children_.size() ? children_[static_cast<std::size_t>(vid)] : kEmpty;
        }

    private:
        void Grow(const int vid)
        {
            if(vid >= 0 && static_cast<std::size_t>(vid) >= children_.size())
                children_.resize(static_cast<std::size_t>(vid) + 1);
        }
        std::vector<std::vector<int>> children_;
    };

    /// Moves `vid` under `new_parent`, joined by an edge of cost `edge_cost`.
    /// g_cost and time of `vid` and of all its descendants change by the same
    /// amount. `new_parent` must not be `vid` or one of its descendants.
    /// Calls observer.on_vertex_reparented, if set. Returns the old parent.
    inline int Reparent(Tree& tree, TreeChildren& children, const int vid, const int new_parent, const double edge_cost,
                        const TreeObserver* observer = nullptr)
    {
        TreeVertex& v          = tree[vid];
        const int   old_parent = v.parent;
        const double d_cost    = tree[new_parent].g_cost + edge_cost - v.g_cost;
        const int    d_time    = tree[new_parent].time + 1 - v.time;
        children.Remove(old_parent, vid);
        children.Add(new_parent, vid);
        v.parent = new_parent;
        std::vector<int> stack{vid};
        while(!stack.empty())
        {
            const int u = stack.back();
            stack.pop_back();
            tree[u].g_cost += d_cost;
            tree[u].time += d_time;
            for(const int c : children.Of(u))
                stack.push_back(c);
        }
        if(observer && observer->on_vertex_reparented)
            observer->on_vertex_reparented(tree, vid, old_parent);
        return old_parent;
    }

    /// Why ExtendFrom stopped.
    enum class ExtendStop
    {
        kSteps,     ///< it made all its steps
        kBlocked,   ///< the next state was in collision
        kRejected,  ///< the tree did not accept the next state
        kReached,   ///< it reached the target
        kDone,      ///< stop() asked (e.g. solved)
    };

    [[nodiscard]] inline const char* ToString(const ExtendStop s)
    {
        switch(s)
        {
        case ExtendStop::kSteps:
            return "made all its steps";
        case ExtendStop::kBlocked:
            return "blocked by an obstacle";
        case ExtendStop::kRejected:
            return "rejected by the tree";
        case ExtendStop::kReached:
            return "reached the target";
        case ExtendStop::kDone:
            return "solved";
        }
        return "?";
    }

    struct ExtendParams
    {
        int    min_steps  = 20;
        int    max_steps  = 100;
        double prob_steer = 1.0;  // otherwise apply one random control
        double reach_tol  = 5;    // stop when within this distance of the target
    };

    /// One tree extension: `add(parent)` records the
    /// vehicle's current state as a child of `parent` and returns the new id or
    /// kNone (rejected); `stop()` is checked every step (e.g. solved). Returns
    /// the steps made; `why`, if given, receives the reason it stopped.
    template <Vehicle V, typename AddFn, typename StopFn>
    int ExtendFrom(V& vehicle, const Tree& tree, const int vid, const Point2& target, const ExtendParams& p, Rng& rng,
                   AddFn&& add, StopFn&& stop, ExtendStop* why = nullptr)
    {
        ExtendStop  ignored;
        ExtendStop& reason = why ? *why : ignored;
        const bool steer    = UniformReal(rng) < p.prob_steer;
        const int  nr_steps = static_cast<int>(UniformInt(rng, p.min_steps, p.max_steps));
        int        parent   = vid;
        vehicle.SetState(tree[vid].state);
        if(steer)
            vehicle.StartSteerToPosition(rng);
        else
            vehicle.SampleControl(rng);
        // The checks run in the same order as before, so `why` changes no result.
        int i = 0;
        for(; i < nr_steps && !stop(); ++i)
        {
            if(steer)
                vehicle.SteerToPosition(target, rng);
            vehicle.SimulateOneStep(rng);
            if(!vehicle.IsStateValid())
            {
                reason = ExtendStop::kBlocked;
                return i;
            }
            const int vnew = add(parent);
            if(vnew == kNone)
            {
                reason = ExtendStop::kRejected;
                return i;
            }
            if(steer && HasReachedPosition(vehicle, target, p.reach_tol))
            {
                reason = stop() ? ExtendStop::kDone : ExtendStop::kReached;
                return i;
            }
            parent = vnew;
        }
        reason = stop() ? ExtendStop::kDone : ExtendStop::kSteps;
        return i;
    }
}
