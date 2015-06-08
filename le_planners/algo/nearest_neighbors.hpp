#pragma once
// Nearest-neighbour index used by the tree planners and the PRM: GNAT by
// default, or a plain linear scan. Standard library only.
//
// Both backends return exactly the same answers: the nearest by
// (distance, key), so ties go to the smallest key. Switching backends changes
// speed only, never a planner's output (see docs/DECISIONS.md).

#include "le_planners/algo/gnat.hpp"
#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    /// Exact nearest neighbours by linear scan. O(n) per query; the reference
    /// the GNAT is tested against.
    class LinearScan
    {
    public:
        template <typename PairDist>
        void Add(const int key, PairDist&& /*unused*/)
        {
            keys_.push_back(key);
        }
        void Add(const int key) { keys_.push_back(key); }
        void Clear() { keys_.clear(); }
        [[nodiscard]] std::size_t Size() const { return keys_.size(); }

        /// Key minimising (dist(key), key), or kNone if empty.
        template <typename DistFn>
        [[nodiscard]] int Nearest(DistFn&& dist, const int exclude = kNone) const
        {
            int    best  = kNone;
            double dbest = kInfinity;
            for(const int k : keys_)
            {
                if(k == exclude)
                    continue;
                const double d = dist(k);
                if(d < dbest || (d == dbest && (best == kNone || k < best)))
                {
                    dbest = d;
                    best  = k;
                }
            }
            return best;
        }

        /// Up to k nearest keys (excluding `exclude`), closest first; ties by key.
        template <typename DistFn>
        [[nodiscard]] std::vector<int> KNearest(DistFn&& dist, const std::size_t k, const int exclude = kNone) const
        {
            std::vector<std::pair<double, int>> all;
            all.reserve(keys_.size());
            for(const int key : keys_)
                if(key != exclude)
                    all.emplace_back(dist(key), key);
            const std::size_t kk = std::min(k, all.size());
            std::partial_sort(all.begin(), all.begin() + static_cast<long>(kk), all.end());
            std::vector<int> out;
            out.reserve(kk);
            for(std::size_t i = 0; i < kk; ++i)
                out.push_back(all[i].second);
            return out;
        }

    private:
        std::vector<int> keys_;
    };

    enum class NnBackend
    {
        kGnat,
        kLinear,
    };

    struct NearestNeighborsOptions
    {
        NnBackend   backend = NnBackend::kGnat;
        GnatOptions gnat{};
    };

    /// Runtime choice between GNAT and a linear scan, with one interface:
    ///   nn.Add(key, [&](int a, int b) { return metric(data[a], data[b]); });
    ///   int k = nn.Nearest([&](int b) { return metric(query, data[b]); });
    class NearestNeighbors
    {
    public:
        explicit NearestNeighbors(const NearestNeighborsOptions opt = {}) : backend_(opt.backend), gnat_(opt.gnat) {}

        /// Inserts `key`. `pair_dist(a, b)` is the distance between two stored keys
        /// (the GNAT uses it to place the key; the linear scan ignores it).
        template <typename PairDist>
        void Add(const int key, PairDist&& pair_dist)
        {
            if(backend_ == NnBackend::kGnat)
                gnat_.Add(key, pair_dist);
            else
                linear_.Add(key);
        }

        void Clear()
        {
            gnat_.Clear();
            linear_.Clear();
        }

        [[nodiscard]] std::size_t Size() const { return backend_ == NnBackend::kGnat ? gnat_.Size() : linear_.Size(); }
        [[nodiscard]] NnBackend   Backend() const { return backend_; }

        template <typename DistFn>
        [[nodiscard]] int Nearest(DistFn&& dist, const int exclude = kNone) const
        {
            return backend_ == NnBackend::kGnat ? gnat_.Nearest(dist, exclude) : linear_.Nearest(dist, exclude);
        }

        template <typename DistFn>
        [[nodiscard]] std::vector<int> KNearest(DistFn&& dist, const std::size_t k, const int exclude = kNone) const
        {
            return backend_ == NnBackend::kGnat ? gnat_.KNearest(dist, k, exclude) : linear_.KNearest(dist, k, exclude);
        }

    private:
        NnBackend  backend_;
        Gnat       gnat_;
        LinearScan linear_;
    };
}
