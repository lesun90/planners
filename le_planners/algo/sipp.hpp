#pragma once
// Safe Interval Path Planning (Phillips & Likhachev, 2011) on a Roadmap,
// prioritised. One of the multi-agent searches evaluated in [JAIR18]
// (docs/papers/README.md). Standard library only.

#include "le_planners/algo/graph_search.hpp"
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/random.hpp"

#include <algorithm>
#include <numeric>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    namespace detail
    {
        using Intervals = std::vector<std::vector<std::pair<int, int>>>;  // per region: [start, end]

        inline Intervals ComputeSafeIntervals(const Roadmap& rm, const MultiAgentPaths& paths)
        {
            const std::size_t nr = static_cast<std::size_t>(rm.NumRegions());
            Intervals         safe(nr);
            int               max_time = 0;
            for(const auto& p : paths)
                max_time = std::max(max_time, static_cast<int>(p.size()));
            max_time *= static_cast<int>(paths.size());

            std::vector<std::vector<int>> unsafe(nr);
            for(const auto& p : paths)
                for(int i = 0; i < static_cast<int>(p.size()); ++i)
                    unsafe[static_cast<std::size_t>(p[static_cast<std::size_t>(i)])].push_back(i);

            for(std::size_t i = 0; i < nr; ++i)
            {
                std::sort(unsafe[i].begin(), unsafe[i].end());
                int start = 0;
                for(const int t : unsafe[i])
                {
                    if(t - 1 >= start)
                        safe[i].emplace_back(start, t - 1);
                    start = t + 1;
                }
                safe[i].emplace_back(start, max_time);
            }
            return safe;
        }
    }

    template <std::uniform_random_bit_generator G>
    void SippPass(const Roadmap& rm, const MultiAgentQuery& q, G& rng, MultiAgentPaths& paths)
    {
        const int n = static_cast<int>(q.inits.size());
        paths.assign(static_cast<std::size_t>(n), {});
        if(n == 0)
            return;
        std::vector<int> order(static_cast<std::size_t>(n));
        std::iota(order.begin(), order.end(), 0);
        Shuffle(rng, order);

        int rid = order.front();
        paths[static_cast<std::size_t>(rid)] = ShortestPath(rm, q.inits[static_cast<std::size_t>(rid)],
                                                           q.goals[static_cast<std::size_t>(rid)]);
        auto safe = detail::ComputeSafeIntervals(rm, paths);

        using Key = std::vector<int>;  // {region, time, interval start, interval end}
        for(int i = 1; i < n; ++i)
        {
            rid            = order[static_cast<std::size_t>(i)];
            const int goal = q.goals[static_cast<std::size_t>(rid)];
            const int gid  = rm.GoalIndexOfRegion(goal);

            auto movement_ok = [&](const int from, const int to, int t)
            {
                for(int r = 0; r < n; ++r)
                {
                    const auto& other = paths[static_cast<std::size_t>(r)];
                    if(r == rid || other.empty())
                        continue;
                    const int tt = std::min(t, static_cast<int>(other.size()) - 1);
                    if(!rm.EdgesCompatible(from, to, other[static_cast<std::size_t>(tt == 0 ? 0 : tt - 1)],
                                           other[static_cast<std::size_t>(tt)]))
                        return false;
                }
                return true;
            };
            auto add_successors = [&](const Key& u, const int cfg, const double base_cost, const int end_time,
                                      std::vector<std::pair<Key, double>>& out)
            {
                const int start_time = u[1] + 1;
                const auto& iv       = safe[static_cast<std::size_t>(cfg)];
                for(std::size_t k = 0; k < iv.size(); ++k)
                {
                    if(iv[k].first > end_time || iv[k].second < start_time)
                        continue;
                    const int t = std::max(start_time, iv[k].first);
                    if(!movement_ok(u[0], cfg, t))
                        continue;
                    const double cost = k > 0 ? base_cost * (iv[k].first - iv[k - 1].second) : base_cost;
                    out.emplace_back(Key{cfg, t, iv[k].first, iv[k].second}, cost);
                }
            };
            auto out_edges = [&](const Key& u, std::vector<std::pair<Key, double>>& out)
            {
                const auto& reg = rm.regions[static_cast<std::size_t>(u[0])];
                for(std::size_t k = 0; k < reg.neighbors.size(); ++k)
                    if(reg.neighbors[k] != u[0])
                        add_successors(u, reg.neighbors[k], reg.dists[k], u[3] + 1, out);
                // Note: a wait ends at the interval *start* u[2] (docs/STATUS.md).
                add_successors(u, u[0], rm.MinCostToNeighbors(u[0]) * 0.99, u[2] + 1, out);
            };
            auto is_goal = [&](const Key& k)
            {
                if(k[0] != goal)
                    return false;
                for(const auto& iv : safe[static_cast<std::size_t>(k[0])])
                    if(k[1] < iv.first)
                        return false;
                return true;
            };
            auto heuristic = [&](const Key& k) { return gid == kNone ? 0.0 : rm.DistToGoal(k[0], gid); };
            const auto graph = LambdaGraph<Key, decltype(out_edges), decltype(is_goal), decltype(heuristic)>{
                out_edges, is_goal, heuristic};

            const int init = q.inits[static_cast<std::size_t>(rid)];
            const auto& iv0 = safe[static_cast<std::size_t>(init)].front();
            const auto tree = AStar<Key, decltype(graph), VectorIntHash>(Key{init, 0, iv0.first, iv0.second}, graph);
            if(!tree.found)
                break;
            const auto st = tree.PathTo(tree.goal);
            auto&      p  = paths[static_cast<std::size_t>(rid)];
            for(std::size_t k = 0; k + 1 < st.size(); ++k)
                for(int w = 0; w < st[k + 1][1] - st[k][1]; ++w)
                    p.push_back(st[k][0]);
            p.push_back(st.back()[0]);
            safe = detail::ComputeSafeIntervals(rm, paths);
        }
    }

    /// Repeats prioritised SIPP passes with random robot orders until every robot
    /// reaches its goal.
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] MultiAgentPaths Sipp(const Roadmap& rm, const MultiAgentQuery& q, G& rng)
    {
        MultiAgentPaths paths(q.inits.size());
        const long      n     = static_cast<long>(q.inits.size());
        const long tries = UniformInt(rng, std::max<long>(1, n / 2), std::max<long>(1, n / 2));
        for(long iter = 0; iter < tries && !IsSolved(paths, q); ++iter)
            SippPass(rm, q, rng, paths);
        if(!IsSolved(paths, q))
            for(std::size_t r = 0; r < paths.size(); ++r)
                if(paths[r].empty())
                    paths[r] = ShortestPath(rm, q.inits[r], q.goals[r]);
        return paths;
    }
}
