#pragma once
// Windowed Cooperative A* (WHCA*, Silver 2005) on a Roadmap: agents are
// planned in random order through a space-time reservation table. One of the
// multi-agent searches that guide the cooperative planner in [ICAPS17] and
// [JAIR18] (docs/papers/README.md). Standard library only.

#include "le_planners/algo/graph_search.hpp"
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/random.hpp"

#include <algorithm>
#include <map>
#include <numeric>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct CoopAStarOptions
    {
        int depth = 20;  // reservation window
        /// true: if a robot's space-time search fails, use its independent
        /// shortest path. false (the [ICAPS17] setting): abort the pass.
        bool fallback_to_shortest_path = true;
    };

    namespace detail
    {
        using Move = std::pair<int, int>;  // (from region, to region)

        class Reservation
        {
        public:
            void Clear() { table_.clear(); }
            void Reserve(const std::vector<int>& path, const int depth)
            {
                if(path.empty())
                    return;
                for(int i = 0; i < depth; ++i)
                {
                    auto& slot = table_[i];
                    if(i < static_cast<int>(path.size()))
                        slot.emplace_back(i == 0 ? path[0] : path[static_cast<std::size_t>(i - 1)],
                                          path[static_cast<std::size_t>(i)]);
                    else
                        slot.emplace_back(path.back(), path.back());
                }
            }
            [[nodiscard]] const std::vector<Move>* At(const int t) const
            {
                const auto it = table_.find(t);
                return it == table_.end() ? nullptr : &it->second;
            }

        private:
            std::map<int, std::vector<Move>> table_;
        };

        /// Extends each path to its goal and
        /// drop trailing repeats.
        inline void CompletePaths(const Roadmap& rm, const MultiAgentQuery& q, MultiAgentPaths& paths)
        {
            for(std::size_t r = 0; r < paths.size(); ++r)
            {
                auto& p = paths[r];
                if(q.inits[r] == q.goals[r])
                {
                    p.push_back(q.inits[r]);
                    continue;
                }
                const int gid = rm.GoalIndexOfRegion(q.goals[r]);
                if(p.empty() || gid == kNone)
                {
                    p.push_back(q.goals[r]);
                    continue;
                }
                const auto& tail = rm.PathToGoal(p.back(), gid);
                if(!tail.empty())
                    p.insert(p.end(), tail.begin() + 1, tail.end());
                else
                    p.push_back(q.goals[r]);
            }
            for(auto& p : paths)
                while(p.size() >= 2 && p[p.size() - 2] == p.back())
                    p.pop_back();
        }
    }

    /// One cooperative A* pass with a random robot order.
    /// Returns false only when fallback is disabled and a robot fails.
    template <std::uniform_random_bit_generator G>
    bool CoopAStarPass(const Roadmap& rm, const MultiAgentQuery& q, const CoopAStarOptions& opt, G& rng,
                       MultiAgentPaths& paths)
    {
        const int n = static_cast<int>(q.inits.size());
        paths.assign(static_cast<std::size_t>(n), {});
        if(n == 0)
            return true;
        std::vector<int> order(static_cast<std::size_t>(n));
        std::iota(order.begin(), order.end(), 0);
        Shuffle(rng, order);

        detail::Reservation table;
        int rid = order.front();
        paths[static_cast<std::size_t>(rid)] = ShortestPath(rm, q.inits[static_cast<std::size_t>(rid)],
                                                           q.goals[static_cast<std::size_t>(rid)]);
        table.Reserve(paths[static_cast<std::size_t>(rid)], opt.depth);

        using Key = std::vector<int>;  // {region, time}
        for(int i = 1; i < n; ++i)
        {
            rid              = order[static_cast<std::size_t>(i)];
            const int goal   = q.goals[static_cast<std::size_t>(rid)];
            const int gidOfGoal = rm.GoalIndexOfRegion(goal);

            auto compatible = [&](const Key& from, const Key& to)
            {
                if(to[1] == 1)
                    for(int r = 0; r < n; ++r)
                        if(r != rid && !rm.EdgesCompatible(q.inits[static_cast<std::size_t>(r)],
                                                           q.inits[static_cast<std::size_t>(r)], from[0], to[0]))
                            return false;
                if(const auto* slot = table.At(to[1]))
                    for(const auto& [f, t] : *slot)
                        if(!rm.EdgesCompatible(from[0], to[0], f, t))
                            return false;
                return true;
            };
            auto out_edges = [&](const Key& u, std::vector<std::pair<Key, double>>& out)
            {
                const auto& reg  = rm.regions[static_cast<std::size_t>(u[0])];
                const int   next = u[1] + 1;
                for(std::size_t k = 0; k < reg.neighbors.size(); ++k)
                {
                    if(reg.neighbors[k] == u[0])
                        continue;
                    Key v{reg.neighbors[k], next};
                    if(compatible(u, v))
                        out.emplace_back(std::move(v), reg.weights[k]);
                }
                Key wait{u[0], next};
                if(compatible(u, wait))
                    out.emplace_back(std::move(wait), u[0] == goal ? 0.0 : rm.MinCostToNeighbors(u[0]) * 0.99);
            };
            auto is_goal   = [&](const Key& k) { return k[1] > opt.depth; };
            auto heuristic = [&](const Key& k)
            {
                if(gidOfGoal == kNone)
                    return PointDistance(rm.regions[static_cast<std::size_t>(k[0])].center,
                                         rm.regions[static_cast<std::size_t>(goal)].center);
                return rm.DistToGoal(k[0], gidOfGoal);
            };
            const auto graph = LambdaGraph<Key, decltype(out_edges), decltype(is_goal), decltype(heuristic)>{
                out_edges, is_goal, heuristic};
            const auto tree = AStar<Key, decltype(graph), VectorIntHash>(Key{q.inits[static_cast<std::size_t>(rid)], 0}, graph);

            auto& path = paths[static_cast<std::size_t>(rid)];
            if(tree.found)
                for(const auto& k : tree.PathTo(tree.goal))
                    path.push_back(k[0]);
            if(path.empty())
            {
                if(!opt.fallback_to_shortest_path)
                    return false;
                path = ShortestPath(rm, q.inits[static_cast<std::size_t>(rid)], goal);
            }
            table.Reserve(path, opt.depth);
        }
        detail::CompletePaths(rm, q, paths);
        return true;
    }

    /// Repeats randomised passes (between n/2 and n
    /// of them) until every robot reaches its goal.
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] MultiAgentPaths CoopAStar(const Roadmap& rm, const MultiAgentQuery& q, const CoopAStarOptions& opt,
                                            G& rng)
    {
        MultiAgentPaths paths(q.inits.size());
        const long      n      = static_cast<long>(q.inits.size());
        const long      tries  = UniformInt(rng, std::max<long>(1, n / 2), std::max<long>(1, n));
        for(long iter = 0; iter < tries && !IsSolved(paths, q); ++iter)
            CoopAStarPass(rm, q, opt, rng, paths);
        return paths;
    }
}
