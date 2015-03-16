#pragma once
// Disjoint set (union-find).
// Standard library only.

#include <utility>
#include <vector>

namespace le_planners::algo
{
    // Disjoint set (union-find with path compression and union by rank).
    class DisjointSet
    {
    public:
        int Make()
        {
            parent_.push_back(static_cast<int>(parent_.size()));
            rank_.push_back(0);
            ++components_;
            return parent_.back();
        }
        [[nodiscard]] int Find(int x)
        {
            while(parent_[static_cast<std::size_t>(x)] != x)
            {
                auto& p = parent_[static_cast<std::size_t>(x)];
                p       = parent_[static_cast<std::size_t>(p)];
                x       = p;
            }
            return x;
        }
        void Join(const int a, const int b)
        {
            int ra = Find(a);
            int rb = Find(b);
            if(ra == rb)
                return;
            if(rank_[static_cast<std::size_t>(ra)] < rank_[static_cast<std::size_t>(rb)])
                std::swap(ra, rb);
            parent_[static_cast<std::size_t>(rb)] = ra;
            if(rank_[static_cast<std::size_t>(ra)] == rank_[static_cast<std::size_t>(rb)])
                ++rank_[static_cast<std::size_t>(ra)];
            --components_;
        }
        [[nodiscard]] bool Same(const int a, const int b) { return Find(a) == Find(b); }
        [[nodiscard]] int  NumComponents() const { return components_; }

    private:
        std::vector<int> parent_;
        std::vector<int> rank_;
        int              components_ = 0;
    };
}
