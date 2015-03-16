// Example: union-find to track connected components.
#include "le_planners/algo/disjoint_set.hpp"
#include <vector>

#include <gtest/gtest.h>

namespace le_planners::algo
{
    TEST(DisjointSet, TracksConnectedComponents)
    {
        DisjointSet ds;
        const int a = ds.Make(), b = ds.Make(), c = ds.Make();
        EXPECT_EQ(ds.NumComponents(), 3);
        ds.Join(a, b);
        EXPECT_TRUE(ds.Same(a, b));
        EXPECT_FALSE(ds.Same(a, c));
        EXPECT_EQ(ds.NumComponents(), 2);
    }
}
