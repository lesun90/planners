#pragma once
// Two agents crossing a 3 x 3 lattice; shared by the Coop A* and SIPP tests.
#include "fixtures.hpp"

#include <gtest/gtest.h>

#include <algorithm>

namespace le_planners::algo::testing
{
    inline namespace crossing
    {
        // 3 x 3 lattice (spacing 10): two agents cross each other's rows.
        //   6 7 8
        //   3 4 5
        //   0 1 2
        struct CrossingFixture
        {
            Roadmap         rm = MakeLattice(3, 3, 10.0, {0, 0});
            MultiAgentQuery query{.inits = {0, 2}, .goals = {8, 6}};
            CrossingFixture()
            {
                rm.min_clearance = 4;
                rm.ComputeGoalData(query.goals);
            }
        };

        inline void ExpectValidPaths(const Roadmap& rm, const MultiAgentPaths& paths, const MultiAgentQuery& q)
        {
            ASSERT_TRUE(IsSolved(paths, q));
            for(std::size_t r = 0; r < paths.size(); ++r)
            {
                EXPECT_EQ(paths[r].front(), q.inits[r]);
                for(std::size_t i = 1; i < paths[r].size(); ++i)  // consecutive regions are equal or adjacent
                {
                    const auto& n = rm.regions[static_cast<std::size_t>(paths[r][i - 1])].neighbors;
                    EXPECT_TRUE(paths[r][i] == paths[r][i - 1] ||
                                std::find(n.begin(), n.end(), paths[r][i]) != n.end());
                }
            }
        }
    }

}
