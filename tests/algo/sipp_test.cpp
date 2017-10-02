// Example: Safe Interval Path Planning (prioritised) on a Roadmap.
#include "crossing_fixture.hpp"
#include "le_planners/algo/sipp.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(Sipp, SolvesCrossing)
    {
        CrossingFixture f;
        Rng             rng(12);
        const auto paths = Sipp(f.rm, f.query, rng);
        ExpectValidPaths(f.rm, paths, f.query);
    }

    TEST(Sipp, SingleAgentNeverCrashes)  // n == 1
    {
        Roadmap rm = MakeLattice(3, 1, 1.0, {0, 0});
        const MultiAgentQuery q{.inits = {0}, .goals = {2}};
        rm.ComputeGoalData(q.goals);
        Rng rng(1);
        EXPECT_TRUE(IsSolved(Sipp(rm, q, rng), q));
    }
}
