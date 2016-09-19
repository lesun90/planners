#pragma once
// Multi-agent path finding on a Roadmap: query/result types and helpers
// shared by Coop A*, SIPP and the team planners. Standard library only.

#include "le_planners/algo/roadmap.hpp"
#include "le_planners/algo/types.hpp"

#include <vector>

namespace le_planners::algo
{
    /// One region path per robot (index = robot id).
    using MultiAgentPaths = std::vector<std::vector<int>>;

    struct MultiAgentQuery
    {
        std::vector<int> inits;  // start region per robot
        std::vector<int> goals;  // goal region per robot
    };

    [[nodiscard]] inline bool IsSolved(const MultiAgentPaths& paths, const MultiAgentQuery& q)
    {
        if(paths.size() != q.goals.size())
            return false;
        for(std::size_t r = 0; r < paths.size(); ++r)
            if(paths[r].empty() || paths[r].back() != q.goals[r])
                return false;
        return true;
    }

    /// Sum over robots of (path length)^2,
    /// where zero-length steps (waits) cost 2.5. kInfinity when unsolved.
    [[nodiscard]] inline double PathsCost(const Roadmap& rm, const MultiAgentPaths& paths, const MultiAgentQuery& q)
    {
        if(!IsSolved(paths, q))
            return kInfinity;
        double total = 0;
        for(const auto& p : paths)
        {
            if(p.empty())
                continue;
            double c = 0;
            for(std::size_t i = 0; i + 1 < p.size(); ++i)
            {
                double d = rm.RegionDistance(p[i], p[i + 1]);
                if(d < 0.1)
                    d = 2.5;
                c += d;
            }
            total += c * c;
        }
        return total;
    }

    /// Shortest roadmap path from `init` to `goal` (precomputed by ComputeGoalData).
    [[nodiscard]] inline std::vector<int> ShortestPath(const Roadmap& rm, const int init, const int goal)
    {
        if(init == goal)
            return {init};
        const int gid = rm.GoalIndexOfRegion(goal);
        if(gid == kNone)
            return {};
        return rm.PathToGoal(init, gid);
    }
}
