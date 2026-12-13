// Example and checks: RRT* with your own vehicle model and a connector.
//
//   1. a world and a robot that implements the Vehicle concept,
//   2. a connector, the exact local planner (here: straight lines),
//   3. RrtStar<Robot, Connector>(robot, connector, goal, options).Run(termination, rng).
#include "fixtures.hpp"

#include "le_planners/algo/rrt_star.hpp"

#include <glog/logging.h>
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace le_planners::algo::testing
{
    namespace
    {
        using Planner = RrtStar<PointRobot, StraightLineConnector>;

        RrtStarOptions Options(const double rewire_factor = 1.0)
        {
            return {.max_step = 2, .goal_bias = 0.05, .rewire_factor = rewire_factor, .dimension = 2, .check_step = 0.1};
        }

        /// Every vertex: its cost is its parent's plus the edge, the edge is
        /// free, and it reaches the root (no cycle).
        void ExpectValidTree(const Planner& p, const World& world)
        {
            const Tree& t = p.GetTree();
            ASSERT_GT(t.Size(), 0);
            EXPECT_EQ(t[0].parent, kNone);
            EXPECT_EQ(t[0].g_cost, 0);
            for(int v = 1; v < t.Size(); ++v)
            {
                const int parent = t[v].parent;
                ASSERT_GE(parent, 0);
                const auto edge = p.GetConnector().Connect(t[parent].cfg, t[v].cfg);
                EXPECT_NEAR(t[v].g_cost, t[parent].g_cost + edge.Length(), 1e-6) << "vertex " << v;
                EXPECT_EQ(t[v].time, t[parent].time + 1) << "vertex " << v;
                for(double s = 0; s <= edge.Length(); s += 0.05)
                    EXPECT_TRUE(world.Free(XY(edge.At(s)), 0.1)) << "edge " << parent << " -> " << v;
                int up = v, steps = 0;  // walks to the root; a cycle would never get there
                while(up != kNone && steps <= t.Size())
                    up = t[up].parent, ++steps;
                EXPECT_EQ(up, kNone) << "cycle above vertex " << v;
            }
        }
    }

    TEST(RrtStar, ReachesGoalAroundObstacle)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        PointRobot robot(world, /*start=*/{2, 2});
        Planner    rrt(robot, StraightLineConnector{}, Disc{18, 18, 1.0}, Options());
        Rng        rng(1);
        ASSERT_EQ(rrt.Run(Termination{.max_iterations = 3000}, rng), PlanStatus::kSolved);
        const Trajectory sol = rrt.Solution();
        EXPECT_LT(PointDistance(XY(sol.cfgs.back()), {18, 18}), 1.0);
        for(const auto& c : sol.cfgs)
            EXPECT_TRUE(world.Free(XY(c), 0.1));
        // The trajectory is the tree path, sampled along its edges: same length.
        EXPECT_NEAR(sol.Length(), rrt.BestCost(), 1e-6);
        ExpectValidTree(rrt, world);
    }

    TEST(RrtStar, TreeStaysValidThroughRewiring)
    {
        World world;
        world.obstacles = {{6, 6, 2}, {14, 6, 2}, {6, 14, 2}, {14, 14, 2}, {10, 10, 1.5}};
        PointRobot robot(world, {1, 1});
        Planner    rrt(robot, StraightLineConnector{}, Disc{19, 19, 1.0}, Options());
        int        reparented = 0, added = 0;
        rrt.observer.on_vertex_added      = [&](const Tree&, int) { ++added; };
        rrt.observer.on_vertex_reparented = [&](const Tree& t, const int v, const int old_parent)
        {
            EXPECT_NE(t[v].parent, old_parent);
            ++reparented;
        };
        Rng rng(2);
        (void)rrt.Run(Termination{.max_iterations = 4000}, rng);
        EXPECT_EQ(added, rrt.GetTree().Size());
        EXPECT_EQ(reparented, rrt.Rewired());
        EXPECT_GT(reparented, 0);
        ExpectValidTree(rrt, world);
    }

    TEST(RrtStar, BestCostNeverIncreases)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        PointRobot robot(world, {2, 2});
        Planner    rrt(robot, StraightLineConnector{}, Disc{18, 18, 1.0}, Options());
        std::vector<double> seen;
        rrt.observer.on_solution_improved = [&](const Tree&, int, const double cost) { seen.push_back(cost); };
        Rng rng(3);
        ASSERT_EQ(rrt.Run(Termination{.max_iterations = 5000}, rng), PlanStatus::kSolved);
        const auto& trace = rrt.Trace().Points();
        ASSERT_EQ(trace.size(), seen.size());
        ASSERT_GE(trace.size(), 2u) << "it should improve on its first solution";
        for(std::size_t i = 1; i < trace.size(); ++i)
        {
            EXPECT_LT(trace[i].cost, trace[i - 1].cost);
            EXPECT_GT(trace[i].iteration, trace[i - 1].iteration);
            EXPECT_GE(trace[i].seconds, trace[i - 1].seconds);
        }
        EXPECT_DOUBLE_EQ(trace.back().cost, rrt.BestCost());
    }

    // Asymptotic optimality, in the simplest case: no obstacle, so the optimum
    // is the straight line to the goal disc.
    TEST(RrtStar, ConvergesToTheStraightLineInAnEmptyWorld)
    {
        World      world;
        PointRobot robot(world, {2, 2});
        Planner    rrt(robot, StraightLineConnector{}, Disc{18, 18, 0.5}, Options());
        Rng        rng(4);
        ASSERT_EQ(rrt.Run(Termination{.max_iterations = 6000}, rng), PlanStatus::kSolved);
        const double optimum = PointDistance({2, 2}, {18, 18}) - 0.5;
        LOG(INFO) << "RRT*: cost " << rrt.BestCost() << ", optimum " << optimum;
        EXPECT_LT(rrt.BestCost(), 1.03 * optimum);
    }

    // rewire_factor 0 is a plain RRT (with exact steering): never rewires, and
    // over a few seeds its paths are longer than those of RRT*.
    TEST(RrtStar, WithoutRewiringItIsAPlainRrtAndCostsMore)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        auto run = [&](const double rewire_factor, const unsigned seed)
        {
            PointRobot robot(world, {2, 2});
            Planner    rrt(robot, StraightLineConnector{}, Disc{18, 18, 1.0}, Options(rewire_factor));
            Rng        rng(seed);
            (void)rrt.Run(Termination{.max_iterations = 3000}, rng);
            return std::pair{rrt.BestCost(), rrt.Rewired()};
        };
        double rrt_total = 0, star_total = 0;
        for(unsigned seed = 1; seed <= 5; ++seed)
        {
            const auto [rrt_cost, rrt_rewired] = run(0, seed);
            EXPECT_EQ(rrt_rewired, 0);
            rrt_total += rrt_cost;
            star_total += run(1, seed).first;
        }
        EXPECT_LT(star_total, 0.9 * rrt_total);
    }

    TEST(RrtStar, StopAtFirstSolution)
    {
        World      world;
        PointRobot robot(world, {2, 2});
        RrtStarOptions opt         = Options();
        opt.stop_at_first_solution = true;
        Planner rrt(robot, StraightLineConnector{}, Disc{18, 18, 1.0}, opt);
        Rng     rng(5);
        ASSERT_EQ(rrt.Run(Termination{.max_iterations = 100000}, rng), PlanStatus::kSolved);
        EXPECT_EQ(rrt.Trace().Points().size(), 1u);
        EXPECT_EQ(rrt.Iterations(), rrt.Trace().Points().front().iteration);
    }

    TEST(RrtStar, InvalidStartIsReported)
    {
        World world;
        world.obstacles = {{2, 2, 1}};
        PointRobot robot(world, {2, 2});
        Planner    rrt(robot, StraightLineConnector{}, Disc{18, 18, 1});
        Rng        rng(1);
        EXPECT_EQ(rrt.Run({.max_iterations = 10}, rng), PlanStatus::kInvalidStart);
    }

    // Reproducibility: the same seed gives the same tree, with either
    // nearest-neighbour backend.
    TEST(RrtStar, SameSeedSameTreeWithEitherNearestNeighborBackend)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        auto run = [&](const NnBackend backend)
        {
            PointRobot     robot(world, {2, 2});
            RrtStarOptions opt = Options();
            opt.nn.backend     = backend;
            Planner rrt(robot, StraightLineConnector{}, Disc{18, 18, 1.0}, opt);
            Rng     rng(9);
            (void)rrt.Run(Termination{.max_iterations = 2000}, rng);
            std::vector<std::pair<int, double>> tree;
            for(const auto& v : rrt.GetTree().vertices)
                tree.emplace_back(v.parent, v.g_cost);
            return tree;
        };
        const auto gnat = run(NnBackend::kGnat);
        EXPECT_EQ(gnat, run(NnBackend::kGnat));
        EXPECT_EQ(gnat, run(NnBackend::kLinear));
    }

    // Dubins paths for a robot that keeps its heading in its configuration.
    TEST(RrtStar, WorksWithTheDubinsConnector)
    {
        World world;
        world.obstacles = {{10, 10, 3}};
        // PointRobot drops the heading; this robot keeps it.
        struct HeadingRobot : PointRobot
        {
            using PointRobot::PointRobot;
            void SetStateFromCfg(const Cfg& c)
            {
                PointRobot::SetStateFromCfg(c);
                theta = c[2];
            }
            [[nodiscard]] Cfg GetCfg() const { return {PointRobot::GetCfg()[0], PointRobot::GetCfg()[1], theta}; }
            [[nodiscard]] Cfg SampleCfg(Rng& rng) const
            {
                Cfg c = PointRobot::SampleCfg(rng);
                c[2]  = UniformReal(rng, -std::numbers::pi, std::numbers::pi);
                return c;
            }
            [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const
            {
                return std::hypot(a[0] - b[0], a[1] - b[1], AngleNormalize(a[2] - b[2], -std::numbers::pi));
            }
            double theta = 0;
        };
        HeadingRobot robot(world, {2, 2});
        RrtStarOptions opt = Options();
        opt.dimension      = 3;
        RrtStar<HeadingRobot, DubinsConnector> rrt(robot, DubinsConnector(1.0), Disc{18, 18, 1.0}, opt);
        Rng                                    rng(6);
        ASSERT_EQ(rrt.Run(Termination{.max_iterations = 4000}, rng), PlanStatus::kSolved);
        const Tree& t = rrt.GetTree();
        for(int v = 1; v < t.Size(); ++v)
        {
            const auto edge = rrt.GetConnector().Connect(t[t[v].parent].cfg, t[v].cfg);
            EXPECT_NEAR(t[v].g_cost, t[t[v].parent].g_cost + edge.Length(), 1e-6);
        }
        EXPECT_GT(rrt.Rewired(), 0);
    }
}
