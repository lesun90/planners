#pragma once
// Types and helpers shared by the team (multi-robot) planners: team
// solutions, composite tree, validity check, multi-agent search callable.
// Standard library only.

#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <functional>
#include <span>
#include <vector>

namespace le_planners::algo
{
    /// A solution for a team: one trajectory per robot (all the same length for
    /// composite planners; padded by holding the last state for decoupled ones).
    struct TeamSolution
    {
        std::vector<Trajectory> robots;
        [[nodiscard]] double AveragePathLength() const
        {
            if(robots.empty())
                return 0;
            double s = 0;
            for(const auto& t : robots)
                s += t.Length();
            return s / static_cast<double>(robots.size());
        }
    };

    /// Type-erased multi-agent search used by the team planners.
    using MultiAgentSearchFn = std::function<MultiAgentPaths(const MultiAgentQuery&, Rng&)>;

    /// Pairwise check used by the composite planners: every robot valid and in a
    /// region, and every pair at least `min_dist` apart.
    template <Vehicle V>
    [[nodiscard]] bool TeamValid(std::span<RobotAgent<V>> agents, const double min_dist, const bool require_region,
                                 Metrics* metrics)
    {
        for(auto& a : agents)
            if(!a.GetVehicle().IsStateValid() || (require_region && a.CurrentRegion() == kNone))
            {
                if(metrics)
                    metrics->Add("CollisionWithObstacle", 1);
                return false;
            }
        for(std::size_t i = 0; i + 1 < agents.size(); ++i)
            for(std::size_t j = i + 1; j < agents.size(); ++j)
                if(PointDistanceSquared(XY(agents[i].GetVehicle().GetCfg()), XY(agents[j].GetVehicle().GetCfg())) <
                   min_dist * min_dist)
                {
                    if(metrics)
                        metrics->Add("CollisionWithRobots", 1);
                    return false;
                }
        return true;
    }

    struct TeamVertex
    {
        std::vector<State> states;
        std::vector<Cfg>   cfgs;
        std::vector<int>   regions;
        int                parent = kNone;
    };

    struct TeamTree
    {
        std::vector<TeamVertex> vertices;
        [[nodiscard]] int Size() const { return static_cast<int>(vertices.size()); }
        [[nodiscard]] const TeamVertex& operator[](const int i) const { return vertices[static_cast<std::size_t>(i)]; }

        [[nodiscard]] TeamSolution Extract(int vid) const
        {
            std::vector<int> path;
            for(; vid >= 0; vid = vertices[static_cast<std::size_t>(vid)].parent)
                path.push_back(vid);
            std::reverse(path.begin(), path.end());
            TeamSolution sol;
            if(path.empty())
                return sol;
            const std::size_t n = vertices[static_cast<std::size_t>(path.front())].states.size();
            sol.robots.resize(n);
            for(const int v : path)
                for(std::size_t r = 0; r < n; ++r)
                {
                    sol.robots[r].states.push_back(vertices[static_cast<std::size_t>(v)].states[r]);
                    sol.robots[r].cfgs.push_back(vertices[static_cast<std::size_t>(v)].cfgs[r]);
                }
            return sol;
        }
    };

    struct TeamObserver
    {
        std::function<void(const TeamTree&, int vid)> on_vertex_added;
    };

    template <Vehicle V>
    [[nodiscard]] TeamVertex SnapshotTeam(std::span<RobotAgent<V>> agents, const int parent)
    {
        TeamVertex v;
        v.parent = parent;
        for(auto& a : agents)
        {
            v.states.push_back(a.GetVehicle().GetState());
            v.cfgs.push_back(a.GetVehicle().GetCfg());
            v.regions.push_back(a.CurrentRegion());
        }
        return v;
    }

    /// Pads every trajectory to the longest one by repeating its last state.
    inline void PadToSameLength(TeamSolution& sol)
    {
        std::size_t n = 0;
        for(const auto& t : sol.robots)
            n = std::max(n, t.cfgs.size());
        for(auto& t : sol.robots)
            while(!t.cfgs.empty() && t.cfgs.size() < n)
            {
                t.cfgs.push_back(t.cfgs.back());
                t.states.push_back(t.states.back());
            }
    }
}
