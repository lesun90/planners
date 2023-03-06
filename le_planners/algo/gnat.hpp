#pragma once
// Geometric Near-neighbour Access Tree (GNAT, Brin 1995) for exact nearest and
// k-nearest queries in any metric space. Standard library only.
//
// - Child degrees follow the share of points (degree * child_size / n).
// - Each pivot is stored once, in its own cell; k-centres never repeats a point.
// - Identical points are kept in one leaf instead of being split forever.
// - Pivot selection uses the index's own fixed-seed generator, so building the
//   index never draws from the caller's Rng (runs stay reproducible).
//
// Results are exactly those of a linear scan: the nearest by (distance, key),
// so ties go to the smallest key. The metric must satisfy the triangle
// inequality (Euclidean distance over (x, y, theta) does).
//
// The index stores int keys only. The caller owns the data and supplies the
// distances:
//   - Add(key, pair_dist)   pair_dist(a, b) = distance between stored keys
//   - Nearest(dist)         dist(k)         = distance from the query to key k

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct GnatOptions
    {
        int degree     = 8;   ///< pivots of the root and the target degree of children
        int min_degree = 4;
        int max_degree = 12;
        int max_leaf   = 50;  ///< a leaf splits once it holds more keys than this
    };

    class Gnat
    {
    public:
        explicit Gnat(const GnatOptions opt = {}) : opt_(Sanitize(opt)) { Clear(); }

        void Clear()
        {
            nodes_.clear();
            nodes_.push_back(Node{.degree = opt_.degree, .split_at = SplitThreshold(opt_.degree)});
            size_      = 0;
            rng_state_ = kSeed;
        }

        [[nodiscard]] std::size_t Size() const { return size_; }

        /// Inserts `key`. `pair_dist(a, b)` returns the distance between two stored keys.
        template <typename PairDist>
        void Add(const int key, PairDist&& pair_dist)
        {
            ++size_;
            int ni = 0;
            while(!nodes_[Idx(ni)].children.empty())
            {
                Node&     n = nodes_[Idx(ni)];
                const int m = static_cast<int>(n.children.size());
                int       best  = 0;
                double    dbest = kInfinity;
                scratch_.resize(Idx(m));
                for(int i = 0; i < m; ++i)
                {
                    scratch_[Idx(i)] = pair_dist(key, nodes_[Idx(n.children[Idx(i)])].pivot);
                    if(scratch_[Idx(i)] < dbest)
                    {
                        dbest = scratch_[Idx(i)];
                        best  = i;
                    }
                }
                for(int i = 0; i < m; ++i)
                    n.Range(i, best, m).Extend(scratch_[Idx(i)]);
                ni = n.children[Idx(best)];
            }
            nodes_[Idx(ni)].keys.push_back(key);
            if(nodes_[Idx(ni)].keys.size() > nodes_[Idx(ni)].split_at)
                Split(ni, pair_dist);
        }

        /// The nearest key by (distance, key), or kNone if empty. `dist(k)` is the
        /// distance from the query to key k.
        template <typename DistFn>
        [[nodiscard]] int Nearest(DistFn&& dist, const int exclude = kNone) const
        {
            const auto r = KNearest(dist, 1, exclude);
            return r.empty() ? kNone : r.front();
        }

        /// Up to k nearest keys (excluding `exclude`), closest first; ties by key.
        template <typename DistFn>
        [[nodiscard]] std::vector<int> KNearest(DistFn&& dist, const std::size_t k, const int exclude = kNone) const
        {
            Heap heap;
            if(k > 0 && size_ > 0)
                Search(0, dist, k, exclude, heap);
            std::vector<int> out(heap.size());
            for(std::size_t i = heap.size(); i-- > 0; heap.pop())
                out[i] = heap.top().second;
            return out;
        }

    private:
        struct Interval
        {
            double lo = kInfinity;
            double hi = -kInfinity;
            void   Extend(const double d)
            {
                lo = std::min(lo, d);
                hi = std::max(hi, d);
            }
        };

        struct Node
        {
            int                   pivot  = kNone;  ///< key of this node's pivot (kNone at the root)
            int                   degree = 0;      ///< pivots to choose when this leaf splits
            std::size_t           split_at = 0;    ///< split once keys.size() exceeds this
            std::vector<int>      keys;            ///< leaf contents (pivots are not repeated here)
            std::vector<int>      children;        ///< node indices, one per pivot
            std::vector<Interval> ranges;          ///< m x m: Range(i, j) = d(pivot_i, keys under child j)

            Interval&       Range(const int i, const int j, const int m) { return ranges[Idx(i * m + j)]; }
            const Interval& Range(const int i, const int j, const int m) const { return ranges[Idx(i * m + j)]; }
        };

        /// Max-heap on (distance, key): top() is the current k-th best.
        using Entry = std::pair<double, int>;
        using Heap  = std::priority_queue<Entry>;

        static constexpr std::uint64_t kSeed = 0x9E3779B97F4A7C15ull;

        static std::size_t Idx(const int i) { return static_cast<std::size_t>(i); }

        static GnatOptions Sanitize(GnatOptions o)
        {
            o.min_degree = std::max(2, o.min_degree);
            o.max_degree = std::max(o.min_degree, o.max_degree);
            o.degree     = std::clamp(o.degree, o.min_degree, o.max_degree);
            o.max_leaf   = std::max(1, o.max_leaf);
            return o;
        }

        [[nodiscard]] std::size_t SplitThreshold(const int degree) const
        {
            return static_cast<std::size_t>(std::max(opt_.max_leaf, degree));
        }

        /// splitmix64: the index's own deterministic generator.
        std::uint64_t NextRandom()
        {
            std::uint64_t z = (rng_state_ += 0x9E3779B97F4A7C15ull);
            z               = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
            z               = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
            return z ^ (z >> 31);
        }

        /// Turns leaf `ni` into an inner node with `degree` pivots chosen by
        /// greedy k-centres (farthest point first).
        template <typename PairDist>
        void Split(const int ni, PairDist& pair_dist)
        {
            std::vector<int> keys = std::move(nodes_[Idx(ni)].keys);
            nodes_[Idx(ni)].keys.clear();
            const int n = static_cast<int>(keys.size());
            const int m = std::min(nodes_[Idx(ni)].degree, n);

            // dists[j * m + i] = d(keys[j], pivot i)
            std::vector<double> dists(Idx(n * m));
            std::vector<double> min_dist(Idx(n), kInfinity);
            std::vector<int>    centers(Idx(m));
            std::vector<int>    center_of(Idx(n), kNone);  // pivot index if keys[j] is a pivot
            double              max_pairwise = 0;

            centers[0] = static_cast<int>(NextRandom() % static_cast<std::uint64_t>(n));
            center_of[Idx(centers[0])] = 0;
            for(int i = 0; i < m; ++i)
            {
                const int c    = keys[Idx(centers[Idx(i)])];
                int       far  = kNone;
                double    dfar = -kInfinity;
                for(int j = 0; j < n; ++j)
                {
                    const double d    = j == centers[Idx(i)] ? 0.0 : pair_dist(keys[Idx(j)], c);
                    dists[Idx(j * m + i)] = d;
                    max_pairwise      = std::max(max_pairwise, d);
                    min_dist[Idx(j)]  = std::min(min_dist[Idx(j)], d);
                    if(center_of[Idx(j)] == kNone && min_dist[Idx(j)] > dfar)
                    {
                        dfar = min_dist[Idx(j)];
                        far  = j;
                    }
                }
                if(i + 1 < m)
                {
                    centers[Idx(i + 1)]   = far;  // never a repeat: chosen pivots are skipped
                    center_of[Idx(far)]   = i + 1;
                }
            }

            if(max_pairwise == 0)
            {
                // All keys coincide: splitting cannot separate them. Stay a leaf
                // and retry when the leaf has doubled.
                nodes_[Idx(ni)].keys = std::move(keys);
                nodes_[Idx(ni)].split_at *= 2;
                return;
            }

            const int first_child = static_cast<int>(nodes_.size());
            for(int i = 0; i < m; ++i)
                nodes_.push_back(Node{.pivot = keys[Idx(centers[Idx(i)])]});
            Node& parent = nodes_[Idx(ni)];
            parent.ranges.assign(Idx(m * m), Interval{});
            parent.children.resize(Idx(m));
            for(int i = 0; i < m; ++i)
                parent.children[Idx(i)] = first_child + i;

            for(int j = 0; j < n; ++j)
            {
                int cell = center_of[Idx(j)];
                if(cell == kNone)
                {
                    cell = 0;
                    for(int i = 1; i < m; ++i)
                        if(dists[Idx(j * m + i)] < dists[Idx(j * m + cell)])
                            cell = i;
                    nodes_[Idx(first_child + cell)].keys.push_back(keys[Idx(j)]);
                }
                for(int i = 0; i < m; ++i)
                    nodes_[Idx(ni)].Range(i, cell, m).Extend(dists[Idx(j * m + i)]);
            }

            for(int i = 0; i < m; ++i)
            {
                Node&     child = nodes_[Idx(first_child + i)];
                const int deg   = static_cast<int>(static_cast<long>(m) * static_cast<long>(child.keys.size()) / n);
                child.degree    = std::clamp(deg, opt_.min_degree, opt_.max_degree);
                child.split_at  = SplitThreshold(child.degree);
            }
            for(int i = 0; i < m; ++i)
                if(nodes_[Idx(first_child + i)].keys.size() > nodes_[Idx(first_child + i)].split_at)
                    Split(first_child + i, pair_dist);
        }

        static void Consider(Heap& heap, const std::size_t k, const int key, const double d, const int exclude)
        {
            if(key == exclude)
                return;
            const Entry e{d, key};
            if(heap.size() < k)
                heap.push(e);
            else if(e < heap.top())
            {
                heap.pop();
                heap.push(e);
            }
        }

        static double Radius(const Heap& heap, const std::size_t k)
        {
            return heap.size() < k ? kInfinity : heap.top().first;
        }

        /// True if no key with d(q, key) in [dq - r, dq + r] can be in `range`.
        /// Prunes only on a strict gap (plus a rounding margin), so a key tied at
        /// distance r is never pruned and ties resolve exactly as in a linear scan.
        static bool Disjoint(const Interval& range, const double dq, const double r)
        {
            const double slack = 1e-9 * (1.0 + std::abs(dq) + (r == kInfinity ? 0.0 : r));
            return dq - r > range.hi + slack || dq + r < range.lo - slack;
        }

        template <typename DistFn>
        void Search(const int ni, DistFn& dist, const std::size_t k, const int exclude, Heap& heap) const
        {
            const Node& n = nodes_[Idx(ni)];
            for(const int key : n.keys)
                Consider(heap, k, key, dist(key), exclude);
            const int m = static_cast<int>(n.children.size());
            if(m == 0)
                return;

            std::vector<double> dq(Idx(m), kInfinity);
            std::vector<char>   alive(Idx(m), 1);
            for(int i = 0; i < m; ++i)
            {
                if(!alive[Idx(i)])
                    continue;
                const int pivot = nodes_[Idx(n.children[Idx(i)])].pivot;
                dq[Idx(i)]      = dist(pivot);
                Consider(heap, k, pivot, dq[Idx(i)], exclude);
                const double r = Radius(heap, k);
                for(int j = 0; j < m; ++j)
                    if(j != i && alive[Idx(j)] && Disjoint(n.Range(i, j, m), dq[Idx(i)], r))
                        alive[Idx(j)] = 0;
            }

            // Visit the surviving children closest pivot first, so the radius shrinks early.
            std::vector<int> order;
            for(int i = 0; i < m; ++i)
                if(alive[Idx(i)])
                    order.push_back(i);
            std::sort(order.begin(), order.end(),
                      [&](const int a, const int b) { return std::pair{dq[Idx(a)], a} < std::pair{dq[Idx(b)], b}; });
            for(const int i : order)
                if(!Disjoint(n.Range(i, i, m), dq[Idx(i)], Radius(heap, k)))
                    Search(n.children[Idx(i)], dist, k, exclude, heap);
        }

        GnatOptions         opt_;
        std::vector<Node>   nodes_;
        std::vector<double> scratch_;
        std::size_t         size_      = 0;
        std::uint64_t       rng_state_ = kSeed;
    };
}
