#pragma once
// A two-robot problem shared by the team-planner tests:
//   robot 0: (2, 2)  -> (2, 18)
//   robot 1: (18, 2) -> (18, 18)
// on a 20 x 20 world with an obstacle in the middle and a 5 x 5 lattice roadmap.
#include "fixtures.hpp"

namespace le_planners::algo::testing
{
    struct TeamFixture
    {
        World                          world;
        Roadmap                        rm;
        std::vector<PointRobot>        robots;
        std::vector<RobotAgent<PointRobot>> agents;
        std::vector<Disc>              goals{{2, 18, 1.5}, {18, 18, 1.5}};

        TeamFixture()
        {
            world.obstacles = {{10, 10, 2}};
            rm              = MakeLattice(5, 5, 4.0, {2, 2}, &world);
            std::vector<int> goal_regions;
            for(const auto& g : goals)
                goal_regions.push_back(rm.Locate(g.Center()));
            rm.ComputeGoalData(goal_regions);

            robots.reserve(2);  // agents keep pointers to the robots
            robots.emplace_back(world, Point2{2, 2});
            robots.emplace_back(world, Point2{18, 2});
            // Small target radii so steering-to-stop ends inside the goal discs.
            const AgentOptions aopt{.tol_reach = 1.0, .sample_radius = 2.0};
            for(int r = 0; r < 2; ++r)
                agents.emplace_back(robots[static_cast<std::size_t>(r)], rm, r, goals[static_cast<std::size_t>(r)], aopt);
        }

        /// The multi-agent search used to guide the planners (any MultiAgentSearchFn works).
        [[nodiscard]] MultiAgentSearchFn CoopSearch() const
        {
            return [this](const MultiAgentQuery& q, Rng& rng) { return CoopAStar(rm, q, CoopAStarOptions{.depth = 10}, rng); };
        }

        [[nodiscard]] bool AtGoals(const TeamSolution& sol) const
        {
            if(sol.robots.size() != goals.size())
                return false;
            for(std::size_t r = 0; r < goals.size(); ++r)
                if(sol.robots[r].Empty() || PointDistance(XY(sol.robots[r].cfgs.back()), goals[r].Center()) > 5)
                    return false;
            return true;
        }
    };

    inline const Termination kTeamBudget{.max_iterations = 200000, .max_seconds = 60};
}
