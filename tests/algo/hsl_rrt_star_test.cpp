// HSL-RRT* (le_planners/algo/hsl_rrt_star.hpp) on a small road with round
// obstacles: no scene, no framework.
//
//   1. a Road: the reference line, the edges, the lane, the goal,
//   2. HslSensing: how far the car is from the obstacles seen so far,
//   3. HslRrtStar(road, sensing, options).Run(termination, rng).
#include "le_planners/algo/hsl_rrt_star.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace le_planners::algo
{
    namespace
    {
        /// A bend to the left, then to the right: 100 m, two lanes.
        Road Bends()
        {
            Road r;
            r.line     = ReferenceLine({0, 0, 0}, {{10, 0}, {15, 0.02}, {20, 0.02}, {30, -0.02}, {25, 0}});
            r.right    = -1.75;
            r.left     = 5.25;
            r.start    = {.s = 3};
            r.target_l = 0;
            r.goal_s   = 95;
            return r;
        }

        /// Round obstacles for a car taken as a disc of radius 0.95.
        struct Obstacles
        {
            std::vector<Disc> discs;  // x, y, radius

            void Add(const Road& road, const double s, const double l, const double radius)
            {
                const Cfg c = road.line.ToCartesian({.s = s, .l = l}).cfg;
                discs.push_back({c[0], c[1], radius});
            }
            [[nodiscard]] double Clearance(const Cfg& c) const
            {
                double d = kInfinity;
                for(const Disc& o : discs)
                    d = std::min(d, PointDistance(XY(c), o.Center()) - o.radius - 0.95);
                return d;
            }
            [[nodiscard]] HslSensing Sensing() const
            {
                return {.clearance = [this](const Cfg& c) { return Clearance(c); }, .look = {}};
            }
        };

        /// Every node: its cost is its parent's plus the cost of a valid curve
        /// from it, its parent lies behind it, and it reaches the root.
        void ExpectValidTree(const HslRrtStar& p, const Obstacles& world)
        {
            const Tree& t = p.GetTree();
            ASSERT_EQ(t.Size(), static_cast<int>(p.Nodes().size()));
            ASSERT_GT(t.Size(), 0);
            EXPECT_EQ(t[0].parent, kNone);
            for(int v = 1; v < t.Size(); ++v)
            {
                const auto& node   = p.Nodes()[static_cast<std::size_t>(v)];
                ASSERT_GE(t[v].parent, 0);
                const auto& parent = p.Nodes()[static_cast<std::size_t>(t[v].parent)];
                EXPECT_LT(parent.sl.s, node.sl.s);  // so there is no cycle either
                const auto edge = p.Connect(parent.sl, node.sl);
                ASSERT_TRUE(edge) << "the curve " << t[v].parent << " -> " << v << " is not valid";
                EXPECT_NEAR(t[v].g_cost, t[t[v].parent].g_cost + edge->second, 1e-6) << v;
                EXPECT_EQ(t[v].time, t[t[v].parent].time + 1);
                for(double s = node.curve.Start(); s < node.curve.End(); s += 0.5)
                {
                    EXPECT_NEAR(node.curve.At(s).l, edge->first.At(s).l, 1e-9);
                    const PathPoint pt = p.GetRoad().line.ToCartesian(node.curve.At(s));
                    EXPECT_GT(world.Clearance(pt.cfg), 0);
                    EXPECT_LE(std::abs(pt.curvature), 1.05 * p.Options().max_curvature);
                }
            }
        }
    }

    TEST(HslRrtStar, DrivesRoundTheObstaclesToTheGoal)
    {
        const Road road = Bends();
        Obstacles  world;
        world.Add(road, 30, 0, 1);
        world.Add(road, 55, 3.5, 1);
        world.Add(road, 75, 0.5, 1);
        HslRrtStar planner(road, world.Sensing());
        Rng        rng(1);
        ASSERT_EQ(planner.Run(Termination{.max_iterations = 20000}, rng), PlanStatus::kSolved);
        const auto& path = planner.Driven();
        EXPECT_GE(planner.Car().s, road.goal_s - 1);
        for(std::size_t i = 0; i < path.size(); ++i)
        {
            EXPECT_GT(world.Clearance(path[i].cfg), 0);
            EXPECT_LE(std::abs(path[i].curvature), 1.05 * planner.Options().max_curvature);
            if(i == 0)
                continue;
            // No jump where one cycle's path ends and the next begins.
            EXPECT_LT(PointDistance(XY(path[i].cfg), XY(path[i - 1].cfg)), 1.0);
            EXPECT_LT(std::abs(AngleNormalize(path[i].cfg[2] - path[i - 1].cfg[2], -std::numbers::pi)), 0.2);
            EXPECT_LT(std::abs(path[i].curvature - path[i - 1].curvature), 0.1);
        }
    }

    TEST(HslRrtStar, StopsExactlyWhereAsked)
    {
        Road road   = Bends();
        road.stop   = true;
        road.stop_l = 3.5;
        road.goal_s = 80;
        HslRrtStar planner(road, {});
        Rng        rng(1);
        ASSERT_EQ(planner.Run(Termination{.max_iterations = 20000}, rng), PlanStatus::kSolved);
        EXPECT_NEAR(planner.Car().s, 80, 1e-9);
        EXPECT_NEAR(planner.Car().l, 3.5, 1e-9);
        EXPECT_NEAR(planner.Car().dl, 0, 1e-9);
    }

    TEST(HslRrtStar, TreeStaysValidThroughRewiring)
    {
        const Road road = Bends();
        Obstacles  world;
        world.Add(road, 25, 0, 1);
        world.Add(road, 40, 3, 1);
        HslRrtStar planner(road, world.Sensing());
        int        added = 0, removed = 0;
        planner.observer.on_edge_added   = [&](const std::vector<Point2>&) { ++added; };
        planner.observer.on_edge_removed = [&](const Point2&, const Point2&) { ++removed; };
        Rng rng(2);
        planner.BeginCycle();
        for(int i = 0; i < 1500; ++i)
            planner.Iterate(rng);
        EXPECT_GT(planner.Stats().rewired, 0);
        EXPECT_EQ(removed, planner.Stats().rewired);
        EXPECT_EQ(added - removed, planner.GetTree().Size() - 1);
        ExpectValidTree(planner, world);
    }

    TEST(HslRrtStar, BestCostNeverIncreasesInACycle)
    {
        const Road road = Bends();
        Obstacles  world;
        world.Add(road, 25, 0, 1);
        HslRrtStar planner(road, world.Sensing());
        Rng        rng(3);
        for(int cycle = 0; cycle < 3; ++cycle)
        {
            planner.BeginCycle();
            double best = planner.BestCost();
            int    improved = 0;
            for(int i = 0; i < 400; ++i)
            {
                planner.Iterate(rng);
                EXPECT_LE(planner.BestCost(), best + 1e-9);
                improved += planner.BestCost() < best;
                best = planner.BestCost();
            }
            EXPECT_GT(improved, 1);
            ASSERT_TRUE(planner.FinishCycle());
        }
    }

    // Nothing new on the road: the next cycle's tree starts as the rest of the
    // last solution, the very same path.
    TEST(HslRrtStar, HistoryReplaysTheRestOfTheLastSolution)
    {
        const Road road = Bends();
        Obstacles  world;
        world.Add(road, 25, 0, 1);
        HslRrtStar planner(road, world.Sensing());
        Rng        rng(4);
        planner.BeginCycle();
        for(int i = 0; i < 400; ++i)
            planner.Iterate(rng);
        ASSERT_TRUE(planner.FinishCycle());
        const auto plan    = planner.Plan();
        const auto history = planner.History();
        const auto ahead   = std::count_if(history.begin(), history.end(), [&](const SlState& h) { return h.s > planner.Car().s; });
        ASSERT_GT(ahead, 0);

        planner.BeginCycle();
        EXPECT_EQ(planner.Stats().history_kept, ahead);
        EXPECT_EQ(planner.Stats().history_rejected, 0);
        ASSERT_EQ(planner.GetTree().Size(), ahead + 1);
        const auto& last = planner.Nodes().back();
        EXPECT_NEAR(last.sl.s, plan.back().End(), 1e-9);
        // Along the path to the last node. Replaying may find a cheaper
        // parent that skips a node, so the cost is the bound, not the shape.
        double rest = 0;
        for(const Quintic& q : plan)
            if(q.End() > planner.Car().s)
            {
                const auto edge = planner.Connect(q.At(std::max(q.Start(), planner.Car().s)), q.At(q.End()));
                ASSERT_TRUE(edge);
                rest += edge->second;
            }
        EXPECT_LE(planner.GetTree()[planner.GetTree().Size() - 1].g_cost, rest + 1e-6);
    }

    // Once the goal does not move, the history alone is a solution.
    TEST(HslRrtStar, ValidHistoryIsASolutionBeforeAnySample)
    {
        Road road   = Bends();
        road.goal_s = 35;  // within the first cycle's reach
        HslRrtStar planner(road, {});
        Rng        rng(5);
        planner.BeginCycle();
        for(int i = 0; i < 300; ++i)
            planner.Iterate(rng);
        ASSERT_TRUE(planner.FinishCycle());
        ASSERT_FALSE(planner.Arrived());
        planner.BeginCycle();
        EXPECT_TRUE(planner.Solved());
    }

    TEST(HslRrtStar, HistoryThatANewObstacleBlocksIsRejected)
    {
        const Road road = Bends();
        Obstacles  world;
        HslRrtStar planner(road, world.Sensing());
        Rng        rng(6);
        planner.BeginCycle();
        for(int i = 0; i < 300; ++i)
            planner.Iterate(rng);
        ASSERT_TRUE(planner.FinishCycle());
        const SlState blocked = planner.History().back();
        world.Add(road, blocked.s, blocked.l, 1);  // seen only now
        planner.BeginCycle();
        EXPECT_GE(planner.Stats().history_rejected, 1);
        for(const auto& n : planner.Nodes())
            EXPECT_FALSE(n.sl.s == blocked.s && n.sl.l == blocked.l);
        for(int i = 0; i < 300; ++i)
            planner.Iterate(rng);
        EXPECT_TRUE(planner.Solved());
        ExpectValidTree(planner, world);
    }

    TEST(HslRrtStar, WithoutHistoryEveryCycleStartsFromTheCarAlone)
    {
        HslRrtStar planner(Bends(), {}, {.use_history = false});
        Rng        rng(7);
        planner.BeginCycle();
        for(int i = 0; i < 300; ++i)
            planner.Iterate(rng);
        ASSERT_TRUE(planner.FinishCycle());
        planner.BeginCycle();
        EXPECT_EQ(planner.GetTree().Size(), 1);
        EXPECT_EQ(planner.Stats().history_kept, 0);
    }

    TEST(HslRrtStar, GivesUpWhereTheRoadIsClosed)
    {
        const Road road = Bends();
        Obstacles  world;
        for(const double l : {-1.0, 1.0, 3.0, 5.0})
            world.Add(road, 30, l, 1.2);
        HslRrtStar planner(road, world.Sensing(), {.cycle_iterations = 50, .max_stalls = 3});
        Rng        rng(8);
        EXPECT_EQ(planner.Run(Termination{.max_iterations = 100000}, rng), PlanStatus::kFailed);
        EXPECT_EQ(planner.Stats().stalls, 3);
        EXPECT_FALSE(planner.Arrived());
    }

    TEST(HslRrtStar, RefusesAStartOnAnObstacle)
    {
        const Road road = Bends();
        Obstacles  world;
        world.Add(road, 3, 0, 1);
        HslRrtStar planner(road, world.Sensing());
        Rng        rng(9);
        EXPECT_EQ(planner.Run(Termination{.max_iterations = 100}, rng), PlanStatus::kInvalidStart);
    }

    TEST(HslRrtStar, SameSeedSameRun)
    {
        const Road road = Bends();
        Obstacles  world;
        world.Add(road, 30, 0, 1);
        const auto run = [&](const unsigned seed)
        {
            HslRrtStar planner(road, world.Sensing());
            Rng        rng(seed);
            (void)planner.Run(Termination{.max_iterations = 20000}, rng);
            std::vector<Cfg> cfgs;
            for(const auto& p : planner.Driven())
                cfgs.push_back(p.cfg);
            return cfgs;
        };
        EXPECT_EQ(run(7), run(7));
        EXPECT_NE(run(7), run(8));
    }
}
