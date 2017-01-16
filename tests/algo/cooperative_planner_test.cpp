// Example: the cooperative multi-robot planner (ICAPS'17). It needs a Roadmap
// and a multi-agent search (any MultiAgentSearchFn: Coop A*, SIPP, your own).
#include "le_planners/algo/cooperative_planner.hpp"
#include "team_fixture.hpp"
#include <glog/logging.h>

#include <gtest/gtest.h>

#include <vector>

namespace le_planners::algo::testing
{
    TEST(CooperativePlanner, SolvesTwoRobots)
    {
        TeamFixture f;
        CooperativePlanner<PointRobot> planner(f.agents, f.rm, f.CoopSearch(),
                                               CooperativeOptions{.min_steps = 5, .max_steps = 30});
        Metrics metrics;
        planner.metrics = &metrics;

        Rng        rng(21);
        const auto status = planner.Run(kTeamBudget, rng);
        ASSERT_EQ(status, PlanStatus::kSolved);
        const TeamSolution sol = planner.Solution();
        LOG(INFO) << "cooperative: " << planner.GetTree().Size() << " vertices, " << planner.NumGroups()
                  << " groups, " << metrics.Get("NrFindPath") << " discrete searches";
        EXPECT_TRUE(f.AtGoals(sol));
        // Composite solution: all robots have the same number of states, and
        // the robots never get closer than the minimum distance.
        ASSERT_EQ(sol.robots[0].cfgs.size(), sol.robots[1].cfgs.size());
        for(std::size_t i = 0; i < sol.robots[0].cfgs.size(); ++i)
            EXPECT_GE(PointDistance(XY(sol.robots[0].cfgs[i]), XY(sol.robots[1].cfgs[i])), 4.0 - 1e-9);
    }

    // Reproducibility: same seed and iteration limit, same solution.
    TEST(CooperativePlanner, SameSeedSameSolution)
    {
        auto run = []
        {
            TeamFixture                    f;
            CooperativePlanner<PointRobot> planner(f.agents, f.rm, f.CoopSearch(),
                                                   CooperativeOptions{.min_steps = 5, .max_steps = 30});
            Rng rng(21);
            (void)planner.Run(Termination{.max_iterations = 200000}, rng);
            std::vector<std::vector<Cfg>> cfgs;
            for(const auto& t : planner.Solution().robots)
                cfgs.push_back(t.cfgs);
            return cfgs;
        };
        const auto first = run();
        EXPECT_FALSE(first.empty());
        EXPECT_EQ(first, run());
    }
}

