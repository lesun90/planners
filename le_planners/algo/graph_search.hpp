#pragma once
// Generic A* / Dijkstra over implicit graphs. Standard library only.
//
// Usage:
//
//   struct MyGraph {
//     void OutEdges(int u, std::vector<std::pair<int,double>>& out) const;
//     bool IsGoal(int u) const;
//     double Heuristic(int u) const;   // return kInfinity to prune a vertex
//   };
//   auto tree = le_planners::algo::AStar(start, graph);
//   if (tree.found) auto path = tree.PathTo(tree.goal);
//
// Closed set, decrease-key on
// open vertices, vertices with an infinite heuristic are never opened, and the
// search runs to exhaustion when no vertex satisfies IsGoal (used to compute
// shortest-path trees towards every vertex).

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <concepts>
#include <functional>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    /// Graph interface required by AStar.
    template <typename G, typename Key>
    concept SearchGraph = requires(const G& g, const Key& u, std::vector<std::pair<Key, double>>& out) {
        g.OutEdges(u, out);
        { g.IsGoal(u) } -> std::convertible_to<bool>;
        { g.Heuristic(u) } -> std::convertible_to<double>;
    };

    /// Result of a best-first search: the search tree plus the goal (if any).
    template <typename Key, typename Hash = std::hash<Key>>
    struct SearchTree
    {
        struct Node
        {
            Key    parent;
            double g = 0;
            double h = 0;
        };

        bool                                  found = false;
        Key                                   goal{};
        std::unordered_map<Key, Node, Hash>   nodes;

        [[nodiscard]] bool Reached(const Key& u) const { return nodes.contains(u); }

        /// Cost from the start to u (kInfinity if u was never reached).
        [[nodiscard]] double CostTo(const Key& u) const
        {
            const auto it = nodes.find(u);
            return it == nodes.end() ? kInfinity : it->second.g;
        }

        /// Path u -> ... -> start. Empty if unreached.
        [[nodiscard]] std::vector<Key> ReversePathTo(const Key& u) const
        {
            std::vector<Key> rpath;
            if(!Reached(u))
                return rpath;
            Key p = u;
            Key v;
            do
            {
                v = p;
                rpath.push_back(v);
                p = nodes.find(v)->second.parent;
            } while(!(v == p));
            return rpath;
        }

        /// Path start -> ... -> u. Empty if unreached.
        [[nodiscard]] std::vector<Key> PathTo(const Key& u) const
        {
            auto path = ReversePathTo(u);
            std::reverse(path.begin(), path.end());
            return path;
        }
    };

    struct AStarOptions
    {
        /// Return as soon as a goal vertex is *generated*.
        bool break_early = false;
    };

    /// A* search from `start`. With a zero heuristic and no goal this is Dijkstra.
    template <typename Key, typename G, typename Hash = std::hash<Key>>
        requires SearchGraph<G, Key>
    [[nodiscard]] SearchTree<Key, Hash> AStar(const Key& start, const G& graph, const AStarOptions& opt = {})
    {
        using Tree = SearchTree<Key, Hash>;
        Tree tree;

        struct Entry
        {
            double f;
            long   order;  // FIFO among equal f (stable, deterministic)
            Key    key;
        };
        auto cmp = [](const Entry& a, const Entry& b)
        {
            return a.f > b.f || (a.f == b.f && a.order > b.order);
        };
        std::priority_queue<Entry, std::vector<Entry>, decltype(cmp)> open(cmp);
        std::unordered_set<Key, Hash>                                closed;
        long                                                         order = 0;

        tree.nodes.emplace(start, typename Tree::Node{start, 0.0, graph.Heuristic(start)});
        open.push({tree.nodes[start].h, order++, start});

        std::vector<std::pair<Key, double>> edges;
        while(!open.empty())
        {
            const Entry top = open.top();
            open.pop();
            if(closed.contains(top.key))
                continue;  // stale entry (lazy decrease-key)
            const auto  u     = top.key;
            const auto  nodeu = tree.nodes.find(u)->second;
            if(top.f > nodeu.g + nodeu.h)
                continue;  // stale
            closed.insert(u);

            if(graph.IsGoal(u))
            {
                tree.found = true;
                tree.goal  = u;
                return tree;
            }

            edges.clear();
            graph.OutEdges(u, edges);
            // Edges are iterated in reverse order (fixed tie-breaking).
            for(auto it = edges.rbegin(); it != edges.rend(); ++it)
            {
                const Key&   v    = it->first;
                const double cost = it->second;
                if(closed.contains(v))
                    continue;
                const double g   = nodeu.g + cost;
                auto         cur = tree.nodes.find(v);
                if(cur == tree.nodes.end())
                {
                    const double h = graph.Heuristic(v);
                    if(h == kInfinity)
                        continue;
                    tree.nodes.emplace(v, typename Tree::Node{u, g, h});
                    open.push({g + h, order++, v});
                    if(opt.break_early && graph.IsGoal(v))
                    {
                        tree.found = true;
                        tree.goal  = v;
                        return tree;
                    }
                }
                else if(g < cur->second.g)
                {
                    cur->second.parent = u;
                    cur->second.g      = g;
                    open.push({g + cur->second.h, order++, v});
                }
            }
        }
        return tree;
    }

    /// Convenience adapter: build a SearchGraph from three callables.
    template <typename Key, typename OutEdgesFn, typename IsGoalFn, typename HeuristicFn>
    struct LambdaGraph
    {
        OutEdgesFn  out_edges;
        IsGoalFn    is_goal;
        HeuristicFn heuristic;

        void OutEdges(const Key& u, std::vector<std::pair<Key, double>>& out) const { out_edges(u, out); }
        [[nodiscard]] bool   IsGoal(const Key& u) const { return is_goal(u); }
        [[nodiscard]] double Heuristic(const Key& u) const { return heuristic(u); }
    };

    /// Hash for std::vector<int> keys (space-time / multi-agent searches).
    struct VectorIntHash
    {
        std::size_t operator()(const std::vector<int>& v) const noexcept
        {
            std::size_t h = v.size();
            for(const int x : v)
                h ^= std::hash<int>{}(x) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return h;
        }
    };
}
