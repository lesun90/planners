// Example: optimal assignment of robots to goals.
#include "le_planners/algo/hungarian.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo
{
    TEST(Hungarian, SquareMatrix)
    {
        // cost[robot][goal]
        const std::vector<std::vector<double>> cost{{4, 1, 3}, {2, 0, 5}, {3, 2, 2}};
        const auto res = SolveAssignment(cost);
        EXPECT_EQ(res.assignment, (std::vector<int>{1, 0, 2}));
        EXPECT_DOUBLE_EQ(res.cost, 5.0);
    }

    TEST(Hungarian, MoreRobotsThanGoalsLeavesSomeUnassigned)
    {
        const std::vector<std::vector<double>> cost{{1}, {5}, {3}};
        const auto res = SolveAssignment(cost);
        EXPECT_EQ(res.assignment, (std::vector<int>{0, -1, -1}));
        EXPECT_DOUBLE_EQ(res.cost, 1.0);
    }

    TEST(Hungarian, EmptyInputsAreFine)
    {
        EXPECT_TRUE(SolveAssignment({}).assignment.empty());
        EXPECT_EQ(SolveAssignment({{}, {}}).assignment, (std::vector<int>{-1, -1}));
    }
}
