// The steppable best-first search (le_planners/algo/best_first.hpp): the same
// costs as AStar, one expansion at a time, with a payload and hooks.
#include "le_planners/algo/best_first.hpp"
#include "le_planners/algo/graph_search.hpp"
#include "le_planners/algo/random.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>

namespace le_planners::algo::testing
{
    namespace
    {
        // A random grid, 8-connected, about 25% blocked.
        struct Grid
        {
            int               w = 30, h = 20;
            std::vector<bool> blocked;
            int               goal = 0;

            explicit Grid(const std::uint64_t seed)
            {
                Rng rng(seed);
                blocked.resize(static_cast<std::size_t>(w * h));
                for(auto&& b : blocked)
                    b = UniformReal(rng) < 0.25;
                blocked[0] = false;
                goal       = w * h - 1;
                blocked[static_cast<std::size_t>(goal)] = false;
            }
            void OutEdges(const int u, std::vector<std::pair<int, double>>& out) const
            {
                const int x = u % w, y = u / w;
                for(int dy = -1; dy <= 1; ++dy)
                    for(int dx = -1; dx <= 1; ++dx)
                    {
                        const int nx = x + dx, ny = y + dy;
                        if((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= h)
                            continue;
                        const int v = nx + ny * w;
                        if(!blocked[static_cast<std::size_t>(v)])
                            out.emplace_back(v, std::hypot(dx, dy));
                    }
            }
            [[nodiscard]] bool   IsGoal(const int u) const { return u == goal; }
            [[nodiscard]] double Heuristic(const int u) const
            {
                return std::hypot(u % w - goal % w, u / w - goal / w);
            }
        };

        /// Runs BestFirstSearch on the grid; the payload is the step count.
        struct Outcome
        {
            double cost     = kInfinity;
            long   expanded = 0;
            int    steps    = 0;
        };
        Outcome Search(const Grid& g, const double weight = 1.0)
        {
            BestFirstSearch<int, int> s(weight);
            s.Start(0, g.Heuristic(0), 0);
            std::vector<std::pair<int, double>> out;
            while(true)
            {
                const int u = s.Pop();
                if(u == kNone)
                    return {kInfinity, s.Expanded(), 0};
                if(g.IsGoal(s[u].key))
                    return {s[u].g, s.Expanded(), s[u].data};
                out.clear();
                g.OutEdges(s[u].key, out);
                for(const auto& [v, c] : out)
                    s.Offer(v, u, s[u].g + c, g.Heuristic(v), s[u].data + 1);
            }
        }
    }

    TEST(BestFirstSearch, SameCostAsAStar)
    {
        int solved = 0;
        for(std::uint64_t seed = 1; seed <= 30; ++seed)
        {
            const Grid g(seed);
            const auto tree = AStar<int>(0, g);
            const Outcome  r    = Search(g);
            ASSERT_EQ(tree.found, r.cost < kInfinity) << "seed " << seed;
            if(tree.found)
            {
                EXPECT_NEAR(r.cost, tree.CostTo(tree.goal), 1e-9) << "seed " << seed;
                ++solved;
            }
        }
        EXPECT_GT(solved, 10);
    }

    TEST(BestFirstSearch, WeightedIsBoundedAndExpandsLess)
    {
        long plain = 0, weighted = 0;
        for(std::uint64_t seed = 1; seed <= 30; ++seed)
        {
            const Grid g(seed);
            const Outcome  a = Search(g), b = Search(g, 2.0);
            if(a.cost == kInfinity)
                continue;
            EXPECT_LE(b.cost, 2.0 * a.cost + 1e-9);
            plain += a.expanded;
            weighted += b.expanded;
        }
        EXPECT_LT(weighted, plain);
    }

    TEST(BestFirstSearch, ImprovesOpenNodesAndNeverReopensClosedOnes)
    {
        BestFirstSearch<int, char> s;
        int                        improved = 0, added = 0;
        s.observer.on_added    = [&](const auto&, int) { ++added; };
        s.observer.on_improved = [&](const auto& search, const int id, const int old_parent, const char old)
        {
            ++improved;
            EXPECT_EQ(old_parent, 0);
            EXPECT_EQ(old, 'a');
            EXPECT_EQ(search[id].data, 'b');
        };
        s.Start(10, 0, 's');
        int id1 = kNone;
        EXPECT_EQ(s.Offer(11, 0, 5, 0, 'a', &id1), decltype(s)::OfferResult::kAdded);
        EXPECT_EQ(s.Offer(11, 0, 6, 0, 'x'), decltype(s)::OfferResult::kRejected);  // costlier
        EXPECT_EQ(s.Offer(11, 0, 3, 0, 'b'), decltype(s)::OfferResult::kImproved);
        EXPECT_EQ(improved, 1);
        EXPECT_EQ(s.Pop(), 0);
        EXPECT_EQ(s.Pop(), id1);
        EXPECT_DOUBLE_EQ(s[id1].g, 3);
        EXPECT_EQ(s.Offer(11, 0, 1, 0, 'c'), decltype(s)::OfferResult::kRejected);  // closed
        EXPECT_EQ(s.Pop(), kNone);  // the stale entry of g = 5 is skipped
        EXPECT_EQ(added, 2);
        EXPECT_EQ(s.Expanded(), 2);
        EXPECT_EQ(s.PathTo(id1), (std::vector<int>{0, id1}));
    }

    TEST(BestFirstSearch, TiesAreFirstInFirstOut)
    {
        BestFirstSearch<int, int> s;
        s.Start(0, 0, 0);
        ASSERT_EQ(s.Pop(), 0);
        for(int k = 1; k <= 5; ++k)
            s.Offer(k, 0, 1, 0, 0);
        for(int k = 1; k <= 5; ++k)
            EXPECT_EQ(s[s.Pop()].key, k);
    }
}
