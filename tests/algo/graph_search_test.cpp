// Example: A* on your own graph type.
//
// A graph only needs three members: OutEdges(u, out), IsGoal(u), Heuristic(u).
// Keys can be any hashable type: ints for vertices, vectors for space-time
// states (see coop_astar_test.cpp).
#include "le_planners/algo/graph_search.hpp"

#include <gtest/gtest.h>

#include <cstdlib>

namespace le_planners::algo
{
    namespace
    {
        // 5x5 grid, 4-connected, with a wall at x == 2 except at y == 4.
        struct Maze
        {
            static constexpr int kW = 5;
            int                  goal = 4;  // (4, 0)
            [[nodiscard]] static bool Wall(const int c) { return c % kW == 2 && c / kW != 4; }
            void OutEdges(const int u, std::vector<std::pair<int, double>>& out) const
            {
                const int x = u % kW, y = u / kW;
                if(x + 1 < kW && !Wall(u + 1))
                    out.emplace_back(u + 1, 1.0);
                if(x > 0 && !Wall(u - 1))
                    out.emplace_back(u - 1, 1.0);
                if(y + 1 < kW && !Wall(u + kW))
                    out.emplace_back(u + kW, 1.0);
                if(y > 0 && !Wall(u - kW))
                    out.emplace_back(u - kW, 1.0);
            }
            [[nodiscard]] bool   IsGoal(const int u) const { return u == goal; }
            [[nodiscard]] double Heuristic(const int u) const
            {
                return std::abs(u % kW - goal % kW) + std::abs(u / kW - goal / kW);  // Manhattan, admissible
            }
        };
    }

    TEST(AStar, FindsShortestPathAroundWall)
    {
        const Maze maze;
        const auto tree = AStar<int>(/*start=*/0, maze);

        ASSERT_TRUE(tree.found);
        EXPECT_EQ(tree.goal, 4);
        // Up the left side (4), across the gap (4), down the right side (4).
        EXPECT_DOUBLE_EQ(tree.CostTo(tree.goal), 12.0);
        const auto path = tree.PathTo(tree.goal);
        EXPECT_EQ(path.front(), 0);
        EXPECT_EQ(path.back(), 4);
        EXPECT_EQ(path.size(), 13u);
    }

    TEST(AStar, WithoutGoalComputesShortestPathTree)
    {
        // No vertex is a goal and the heuristic is 0: the search becomes
        // Dijkstra and the returned tree holds the cost to every vertex.
        auto graph = LambdaGraph<int, std::function<void(int, std::vector<std::pair<int, double>>&)>,
                                 std::function<bool(int)>, std::function<double(int)>>{
            [](const int u, std::vector<std::pair<int, double>>& out)
            {
                if(u < 9)
                    out.emplace_back(u + 1, 2.0);
            },
            [](int) { return false; },
            [](int) { return 0.0; }};
        const auto tree = AStar<int>(0, graph);
        EXPECT_FALSE(tree.found);
        EXPECT_DOUBLE_EQ(tree.CostTo(9), 18.0);
        EXPECT_EQ(tree.ReversePathTo(3), (std::vector<int>{3, 2, 1, 0}));
        EXPECT_EQ(tree.CostTo(42), kInfinity);  // unreachable
    }
}
