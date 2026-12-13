#pragma once
// A best-first search (A*, weighted A*, Dijkstra) that the caller drives one
// expansion at a time. Standard library only.
//
// graph_search.hpp's AStar runs to the end in one call, over vertices that
// are only keys. Search-based motion planners (Hybrid A*, state lattices,
// kinodynamic A*) need more:
//   - one expansion per planner iteration, under a Termination, so the viewer
//     can step through it and a time limit can stop it;
//   - a payload per node: Hybrid A* keeps a continuous pose (and the motion
//     that reached it) in each discrete cell, and replaces it when a cheaper
//     one arrives;
//   - hooks for each event, so the tree can be drawn.
//
//   BestFirstSearch<Cell, Pose, CellHash> search;
//   search.Start(start_cell, h0, start_pose);
//   while(!clock.Tick()) {
//     const int u = search.Pop();               // kNone: the open list is empty
//     if(u == kNone || IsGoal(search[u])) break;
//     for(each successor (cell, pose, edge cost) of search[u])
//       search.Offer(cell, u, search[u].g + cost, Heuristic(pose), pose);
//   }
//
// Ties in f are broken by the order nodes were offered (FIFO), so a run is
// deterministic. A closed key is never reopened (no re-expansion): with a
// consistent heuristic this is A*; with an inconsistent one it may return a
// costlier path, as most Hybrid A* implementations accept.

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <functional>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    template <typename Key, typename Payload, typename Hash = std::hash<Key>>
    class BestFirstSearch
    {
    public:
        struct Node
        {
            Key     key{};
            int     parent = kNone;
            double  g      = 0;  ///< cost from the start
            double  h      = 0;  ///< heuristic: estimated cost to the goal
            Payload data{};
            bool    closed = false;  ///< expanded
        };

        /// What Offer did.
        enum class OfferResult
        {
            kAdded,     ///< a new node
            kImproved,  ///< an open node got a lower g: parent, g, h and data replaced
            kRejected,  ///< the key is closed, or its node is no costlier
        };

        /// Hooks for a viewer or a test. All optional.
        struct Observer
        {
            std::function<void(const BestFirstSearch&, int id)> on_added;
            /// `id` got a new parent (and data): its old edge, from `old_parent`, is gone.
            std::function<void(const BestFirstSearch&, int id, int old_parent, const Payload& old_data)> on_improved;
            std::function<void(const BestFirstSearch&, int id)> on_expanded;
        };

        /// f = g + weight * h. weight > 1 is weighted A*: faster, at most
        /// `weight` times the optimal cost with an admissible heuristic.
        explicit BestFirstSearch(const double weight = 1.0) : weight_(weight) {}

        Observer observer;

        /// Clears the search and opens the start node. Returns its id (0).
        int Start(const Key& key, const double h, Payload data)
        {
            nodes_.clear();
            index_.clear();
            open_ = {};
            order_ = 0;
            nodes_.push_back(Node{key, kNone, 0.0, h, std::move(data), false});
            index_.emplace(key, 0);
            open_.push({weight_ * h, order_++, 0});
            if(observer.on_added)
                observer.on_added(*this, 0);
            return 0;
        }

        /// Offers a path to `key` through `parent`, of cost `g`. `id`, if
        /// given, receives the node's id (also when rejected, if it exists).
        OfferResult Offer(const Key& key, const int parent, const double g, const double h, Payload data,
                          int* id = nullptr)
        {
            const auto it = index_.find(key);
            if(it == index_.end())
            {
                const int nid = static_cast<int>(nodes_.size());
                nodes_.push_back(Node{key, parent, g, h, std::move(data), false});
                index_.emplace(key, nid);
                open_.push({g + weight_ * h, order_++, nid});
                if(id)
                    *id = nid;
                if(observer.on_added)
                    observer.on_added(*this, nid);
                return OfferResult::kAdded;
            }
            const int nid = it->second;
            if(id)
                *id = nid;
            Node& n = nodes_[static_cast<std::size_t>(nid)];
            if(n.closed || !(g < n.g))
                return OfferResult::kRejected;
            const int     old_parent = n.parent;
            const Payload old_data   = std::exchange(n.data, std::move(data));
            n.parent                 = parent;
            n.g                      = g;
            n.h                      = h;
            open_.push({g + weight_ * h, order_++, nid});  // the old entry goes stale
            if(observer.on_improved)
                observer.on_improved(*this, nid, old_parent, old_data);
            return OfferResult::kImproved;
        }

        /// Closes and returns the open node of lowest f; kNone if none is left.
        int Pop()
        {
            while(!open_.empty())
            {
                const Entry e = open_.top();
                open_.pop();
                Node& n = nodes_[static_cast<std::size_t>(e.id)];
                if(n.closed || e.f != n.g + weight_ * n.h)
                    continue;  // stale: closed, or improved since
                n.closed = true;
                ++expanded_;
                if(observer.on_expanded)
                    observer.on_expanded(*this, e.id);
                return e.id;
            }
            return kNone;
        }

        [[nodiscard]] const Node& operator[](const int id) const { return nodes_[static_cast<std::size_t>(id)]; }
        [[nodiscard]] int         Size() const { return static_cast<int>(nodes_.size()); }
        [[nodiscard]] long        Expanded() const { return expanded_; }
        [[nodiscard]] bool        OpenEmpty() const { return open_.empty(); }
        [[nodiscard]] double      Weight() const { return weight_; }
        [[nodiscard]] double      F(const int id) const { return (*this)[id].g + weight_ * (*this)[id].h; }

        /// The node of `key`, or kNone.
        [[nodiscard]] int Find(const Key& key) const
        {
            const auto it = index_.find(key);
            return it == index_.end() ? kNone : it->second;
        }

        /// Node ids start -> ... -> id.
        [[nodiscard]] std::vector<int> PathTo(int id) const
        {
            std::vector<int> path;
            for(; id != kNone; id = (*this)[id].parent)
                path.push_back(id);
            std::reverse(path.begin(), path.end());
            return path;
        }

        /// The open nodes, in no order (for drawing).
        template <typename Fn>
        void ForEachOpen(Fn&& fn) const
        {
            for(int i = 0; i < Size(); ++i)
                if(!nodes_[static_cast<std::size_t>(i)].closed)
                    fn(i);
        }

    private:
        struct Entry
        {
            double f;
            long   order;
            int    id;
        };
        struct Later
        {
            bool operator()(const Entry& a, const Entry& b) const
            {
                return a.f > b.f || (a.f == b.f && a.order > b.order);
            }
        };

        double                                           weight_;
        std::vector<Node>                                nodes_;
        std::unordered_map<Key, int, Hash>               index_;
        std::priority_queue<Entry, std::vector<Entry>, Later> open_;
        long                                             order_    = 0;
        long                                             expanded_ = 0;
    };
}
