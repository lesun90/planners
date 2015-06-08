// Example: kinodynamic RRT with your own vehicle model.
//
//   1. a world and a robot that implements the Vehicle concept,
//   2. a goal disc,
//   3. Rrt<Robot>(robot, goal, options).Run(termination, rng).
#include "fixtures.hpp"

#include <glog/logging.h>
#include <gtest/gtest.h>

#include <utility>
#include <vector>

namespace le_planners::algo::testing
{
    TEST(Rrt, ReachesGoalAroundObstacle)
    {
        World world;
        world.obstacles = {{10, 10, 3}};  // a disc in the middle of [0, 20]^2

        PointRobot robot(world, /*start=*/{2, 2});
        Rrt<PointRobot> rrt(robot, Disc{18, 18, 1.0},
                            RrtOptions{.extend = {.min_steps = 5, .max_steps = 20, .reach_tol = 0.5}, .goal_bias = 0.1});

        // Optional: observe the tree as it grows (e.g. to visualise it).
        int added = 0;
        rrt.observer.on_vertex_added = [&](const Tree&, int) { ++added; };

        Rng        rng(1);
        const auto status = rrt.Run(Termination{.max_iterations = 20000, .max_seconds = 30}, rng);

        ASSERT_EQ(status, PlanStatus::kSolved);
        const Trajectory sol = rrt.Solution();
        LOG(INFO) << "RRT: " << rrt.GetTree().Size() << " vertices, path length " << sol.Length();
        EXPECT_EQ(added, rrt.GetTree().Size());
        EXPECT_LT(PointDistance(XY(sol.cfgs.back()), {18, 18}), 1.0);
        for(const auto& c : sol.cfgs)  // every state on the path is collision free
            EXPECT_TRUE(world.Free(XY(c), 0.1));
    }

    TEST(Rrt, InvalidStartIsReported)
    {
        World world;
        world.obstacles = {{2, 2, 1}};
        PointRobot      robot(world, {2, 2});
        Rrt<PointRobot> rrt(robot, Disc{18, 18, 1});
        Rng             rng(1);
        EXPECT_EQ(rrt.Run({.max_iterations = 10}, rng), PlanStatus::kInvalidStart);
    }

    // Reproducibility: the same seed and an iteration limit give the identical
    // tree, whichever nearest-neighbour backend is used.
    TEST(Rrt, SameSeedSameTreeWithEitherNearestNeighborBackend)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        auto run = [&](const NnBackend backend)
        {
            PointRobot      robot(world, {2, 2});
            Rrt<PointRobot> rrt(robot, Disc{18, 18, 1.0},
                                RrtOptions{.extend    = {.min_steps = 5, .max_steps = 20, .reach_tol = 0.5},
                                           .goal_bias = 0.1,
                                           .nn        = {.backend = backend}});
            Rng rng(9);
            (void)rrt.Run(Termination{.max_iterations = 3000}, rng);  // no time limit: deterministic
            std::vector<Cfg> cfgs;
            for(const auto& v : rrt.GetTree().vertices)
                cfgs.push_back(v.cfg);
            return cfgs;
        };
        const auto gnat = run(NnBackend::kGnat);
        EXPECT_EQ(gnat, run(NnBackend::kGnat));
        EXPECT_EQ(gnat, run(NnBackend::kLinear));
    }

    TEST(Rrt, TimeLimitedRunCanBeReplayed)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        auto run = [&](Termination term)
        {
            PointRobot      robot(world, {2, 2});
            Rrt<PointRobot> rrt(robot, Disc{100, 100, 1.0});  // unreachable: runs until a limit
            TerminationReport report;
            term.on_finish = [&](const TerminationReport& r) { report = r; };
            Rng rng(4);
            (void)rrt.Run(term, rng);
            return std::pair{rrt.GetTree().Size(), report};
        };
        const auto [size, report] = run({.max_seconds = 0.2});
        ASSERT_EQ(report.reason, StopReason::kTime);
        // Replay with an iteration limit instead of the clock: identical tree.
        const auto [replay_size, replay] = run({.max_iterations = report.ReplayMaxIterations()});
        EXPECT_EQ(replay.reason, StopReason::kIterations);
        EXPECT_EQ(replay_size, size);
    }
}
