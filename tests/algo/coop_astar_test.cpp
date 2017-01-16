// Example: Cooperative A* on a Roadmap. Inputs are region ids; the output is
// one region path per agent.
#include "crossing_fixture.hpp"
#include "le_planners/algo/coop_astar.hpp"

#include <gtest/gtest.h>

namespace le_planners::algo::testing
{
    TEST(CoopAStar, SolvesCrossing)
    {
        CrossingFixture f;
        Rng             rng(11);
        const auto paths = CoopAStar(f.rm, f.query, CoopAStarOptions{.depth = 10}, rng);
        ExpectValidPaths(f.rm, paths, f.query);
        EXPECT_LT(PathsCost(f.rm, paths, f.query), kInfinity);
    }

    TEST(CoopAStar, SingleAgentIsItsShortestPath)
    {
        Roadmap rm = MakeLattice(4, 1, 1.0, {0, 0});
        const MultiAgentQuery q{.inits = {0}, .goals = {3}};
        rm.ComputeGoalData(q.goals);
        Rng rng(1);
        const auto paths = CoopAStar(rm, q, {}, rng);
        EXPECT_EQ(paths[0], (std::vector<int>{0, 1, 2, 3}));
    }
}
