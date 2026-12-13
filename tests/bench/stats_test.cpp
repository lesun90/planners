// Example: how le_bench summarises runs. Failed runs are not dropped; they
// count at the time limit, so a planner that often fails cannot look fast.
#include "le_planners/bench/stats.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace le_planners::bench
{
    TEST(BenchStats, QuantileInterpolatesLikeNumPy)
    {
        const std::vector<double> v{1, 2, 3, 4};
        EXPECT_DOUBLE_EQ(Quantile(v, 0.5), 2.5);
        EXPECT_DOUBLE_EQ(Quantile(v, 0.25), 1.75);
        EXPECT_DOUBLE_EQ(Quantile(v, 0.0), 1);
        EXPECT_DOUBLE_EQ(Quantile(v, 1.0), 4);
        EXPECT_TRUE(std::isnan(Quantile({}, 0.5)));
    }

    TEST(BenchStats, AllSolved)
    {
        const std::vector<RunSample> runs{{.solved = true, .seconds = 1, .path_length = 10},
                                          {.solved = true, .seconds = 3, .path_length = 20},
                                          {.solved = true, .seconds = 2, .path_length = 30}};
        const Summary s = Summarize(runs, /*time_limit=*/60);
        EXPECT_EQ(s.solved, 3);
        EXPECT_DOUBLE_EQ(s.success_rate, 1.0);
        EXPECT_DOUBLE_EQ(s.time_median.value, 2);
        EXPECT_FALSE(s.time_median.censored);
        EXPECT_DOUBLE_EQ(s.solved_time_mean, 2);
        EXPECT_DOUBLE_EQ(s.path_length_mean, 20);
    }

    TEST(BenchStats, FailuresCountAtTheLimit)
    {
        // 1 of 4 runs solved quickly; the other 3 hit the 60 s limit.
        const std::vector<RunSample> runs{{.solved = true, .seconds = 1},
                                          {.solved = false, .seconds = 60.2},
                                          {.solved = false, .seconds = 60.1},
                                          {.solved = false, .error = true, .seconds = 5}};  // crashed early
        const Summary s = Summarize(runs, 60);
        EXPECT_DOUBLE_EQ(s.success_rate, 0.25);
        EXPECT_EQ(s.errors, 1);
        EXPECT_DOUBLE_EQ(s.time_median.value, 60);  // not 1 s: failures are not dropped
        EXPECT_TRUE(s.time_median.censored);        // reported as "> 60"
        EXPECT_DOUBLE_EQ(s.solved_time_mean, 1);    // over solved runs only
    }

    TEST(BenchStats, IterationLimitedRunsAreNotCensored)
    {
        // No time limit (deterministic runs): failures count with their own time.
        const std::vector<RunSample> runs{{.solved = true, .seconds = 1}, {.solved = false, .seconds = 7}};
        const Summary s = Summarize(runs, std::numeric_limits<double>::infinity());
        EXPECT_DOUBLE_EQ(s.time_median.value, 4);
        EXPECT_FALSE(s.time_median.censored);
    }

    // Anytime planners: the best cost of a run at a time, and the median over
    // runs, where a run with no solution yet is infinite.
    TEST(BenchStats, CostAtTakesTheLastPointBeforeTheTime)
    {
        const std::vector<CostSample> trace{{.seconds = 1, .cost = 50}, {.seconds = 3, .cost = 45}, {.seconds = 7, .cost = 44}};
        EXPECT_TRUE(std::isinf(CostAt(trace, 0.5)));
        EXPECT_DOUBLE_EQ(CostAt(trace, 1), 50);
        EXPECT_DOUBLE_EQ(CostAt(trace, 5), 45);
        EXPECT_DOUBLE_EQ(CostAt(trace, 100), 44);
        EXPECT_TRUE(std::isinf(CostAt({}, 100)));
    }

    TEST(BenchStats, MedianCostIsInfiniteUntilHalfTheRunsHaveASolution)
    {
        const double inf = std::numeric_limits<double>::infinity();
        EXPECT_DOUBLE_EQ(MedianCost({3, 1, 2}), 2);
        EXPECT_DOUBLE_EQ(MedianCost({4, 1, 2, 3}), 2.5);
        EXPECT_DOUBLE_EQ(MedianCost({1, 2, inf}), 2);
        EXPECT_TRUE(std::isinf(MedianCost({1, 2, inf, inf})));
        EXPECT_TRUE(std::isnan(MedianCost({})));
    }
}
