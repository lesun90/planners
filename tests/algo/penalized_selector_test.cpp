// Example: penalised weighted group selection.
#include "le_planners/algo/penalized_selector.hpp"
#include <vector>

#include <gtest/gtest.h>

namespace le_planners::algo
{
    TEST(PenalizedSelector, HeaviestFirstThenPenalised)
    {
        struct G
        {
            double weight;
        };
        PenalizedSelector<int, G> sel(/*penalty=*/0.5, /*min_weight=*/0.1);
        sel.Groups()[1] = {1.0};
        sel.Groups()[2] = {0.8};
        G* g = sel.SelectMax();
        EXPECT_DOUBLE_EQ(g->weight, 1.0);
        sel.Penalize(*g);  // 1.0 -> 0.5
        EXPECT_DOUBLE_EQ(sel.SelectMax()->weight, 0.8);
    }
}
