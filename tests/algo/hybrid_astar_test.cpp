// Tests of HybridAStar (le_planners/algo/hybrid_astar.hpp) with a toy car:
// no scene, no framework.
//   ./le test //tests/algo:hybrid_astar_test
#include "le_planners/algo/geometry2d.hpp"
#include "le_planners/algo/hybrid_astar.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <numbers>

namespace le_planners::algo::testing
{
    namespace
    {
        constexpr double kPi = std::numbers::pi;

        struct Box
        {
            double x0, y0, x1, y1;
        };

        /// A rectangle [0, w] x [0, h] with box obstacles.
        struct Yard
        {
            double           w = 30, h = 20;
            std::vector<Box> boxes;

            /// Distance from p to the nearest box or border (0 inside one).
            [[nodiscard]] double Clearance(const Point2& p) const
            {
                double d = std::min({p[0], p[1], w - p[0], h - p[1]});
                for(const auto& b : boxes)
                {
                    const double dx = std::max({b.x0 - p[0], 0.0, p[0] - b.x1});
                    const double dy = std::max({b.y0 - p[1], 0.0, p[1] - b.y1});
                    d               = std::min(d, std::hypot(dx, dy));
                }
                return std::max(d, 0.0);
            }
        };

        /// A car 4 m long and 1.8 m wide, covered by three discs of radius
        /// 1.0 along its axis. It satisfies the Vehicle concept; only the
        /// configuration and the collision check matter to Hybrid A*.
        class ToyCar
        {
        public:
            static constexpr double kRadius = 1.0;
            explicit ToyCar(const Yard& yard, const Cfg start) : yard_(&yard), c_(start) {}

            [[nodiscard]] State  GetState() const { return {c_[0], c_[1], c_[2]}; }
            void                 SetState(const State& s) { c_ = {s[0], s[1], s[2]}; }
            void                 SetStateFromCfg(const Cfg& c) { c_ = c; }
            [[nodiscard]] Cfg    GetCfg() const { return c_; }
            [[nodiscard]] double GetSpeed() const { return 0; }
            void                 StartSteerToPosition(Rng&) {}
            void                 StartSteerToStop(Rng&) {}
            void                 SteerToPosition(const Point2&, Rng&) {}
            void                 SteerToStop(const Point2&, Rng&) {}
            void                 SampleControl(Rng&) {}
            void                 SimulateOneStep(Rng&) {}
            [[nodiscard]] bool   IsStateValid() const
            {
                for(const auto& p : Discs(c_))
                    if(yard_->Clearance(p) <= kRadius)
                        return false;
                return true;
            }
            [[nodiscard]] Cfg    SampleCfg(Rng&) const { return c_; }
            [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const { return PointDistance(XY(a), XY(b)); }

            [[nodiscard]] static std::vector<Point2> Discs(const Cfg& c)
            {
                std::vector<Point2> d;
                for(const double s : {-1.0, 0.0, 1.0})
                    d.push_back({c[0] + s * std::cos(c[2]), c[1] + s * std::sin(c[2])});
                return d;
            }
            /// The corners of the 4 x 1.8 box.
            [[nodiscard]] static std::vector<Point2> Corners(const Cfg& c)
            {
                std::vector<Point2> v;
                const double        cs = std::cos(c[2]), sn = std::sin(c[2]);
                for(const auto& [lx, ly] : {std::pair{2.0, 0.9}, {-2.0, 0.9}, {-2.0, -0.9}, {2.0, -0.9}})
                    v.push_back({c[0] + cs * lx - sn * ly, c[1] + sn * lx + cs * ly});
                return v;
            }

        private:
            const Yard* yard_;
            Cfg         c_;
        };
        static_assert(Vehicle<ToyCar>);

        /// Blocked cells: the car's centre cannot be anywhere in them.
        OccupancyGrid GridOf(const Yard& yard, const double res)
        {
            return OccupancyGrid::Make({0, 0}, {yard.w, yard.h}, res, [&](const Point2& c)
                                       { return yard.Clearance(c) < ToyCar::kRadius - res * std::numbers::sqrt2 / 2; });
        }

        struct Result
        {
            PlanStatus             status = PlanStatus::kNotSolved;
            double                 cost   = kInfinity;
            long                   expansions = 0;
            int                    switches   = 0;
            std::vector<Cfg>       path;
            std::vector<CarMotion> motions;
            double                 h_start = 0;
        };

        Result Plan(const Yard& yard, const Cfg& start, const GoalPose& goal, HybridAStarOptions opt = {},
                    KinematicCarPrimitives prims = {}, const long max_iterations = 200000)
        {
            ToyCar        car(yard, start);
            OccupancyGrid grid = GridOf(yard, 0.5);
            prims.turning_radius   = opt.cost.turning_radius;
            HybridAStar<ToyCar> planner(car, goal, prims, opt, &grid,
                                        [&](const Cfg& c)
                                        {
                                            for(const auto& p : ToyCar::Corners(c))
                                                if(!InsideConvex(p, goal.region, 1e-6))
                                                    return false;
                                            return true;
                                        });
            Result r;
            r.status     = planner.Run(Termination{.max_iterations = max_iterations});
            r.cost       = planner.Cost();
            r.expansions = planner.Expansions();
            r.switches   = planner.DirectionSwitches();
            r.path       = planner.SolutionCfgs();
            r.motions    = planner.SolutionMotions();
            r.h_start    = planner.Heuristic(start);
            return r;
        }

        /// A yard with a wall across the middle and a gap at the top.
        Yard WallYard()
        {
            Yard y;
            y.boxes = {{14, 0, 16, 13}};
            return y;
        }

        void ExpectValidPath(const Yard& yard, const Result& r, const GoalPose& goal, const double step)
        {
            ASSERT_FALSE(r.path.empty());
            ToyCar car(yard, r.path.front());
            for(std::size_t i = 0; i < r.path.size(); ++i)
            {
                car.SetStateFromCfg(r.path[i]);
                EXPECT_TRUE(car.IsStateValid()) << "sample " << i;
                if(i > 0)  // no jumps between primitives or into the Reeds-Shepp tail
                    EXPECT_LE(PointDistance(XY(r.path[i - 1]), XY(r.path[i])), step + 1e-9) << "sample " << i;
            }
            const Cfg& end = r.path.back();
            EXPECT_LE(PointDistance(XY(end), XY(goal.pose)), goal.position_tol + 1e-9);
            EXPECT_LE(std::abs(AngleNormalize(end[2] - goal.pose[2], -kPi)), goal.heading_tol + 1e-9);
        }
    }

    TEST(KinematicCarPrimitives, ArcsAreExactAndReversible)
    {
        const KinematicCarPrimitives prims{.turning_radius = 4, .steer_samples = 5, .length = 2, .reverse = true};
        std::vector<CarMotion>       ms;
        prims.Motions({0, 0, 0}, ms);
        ASSERT_EQ(ms.size(), 10u);
        for(const auto& m : ms)
        {
            const Cfg a{1, 2, 0.3};
            const Cfg b = prims.At(a, m, m.length);
            // Driving the same arc the other way comes back.
            const Cfg back = prims.At(b, {m.curvature, -m.gear, m.length}, m.length);
            EXPECT_NEAR(back[0], a[0], 1e-9);
            EXPECT_NEAR(back[1], a[1], 1e-9);
            EXPECT_NEAR(AngleNormalize(back[2] - a[2], -kPi), 0, 1e-9);
            // The arc is m.length long: the chord is no longer.
            EXPECT_LE(PointDistance(XY(a), XY(b)), m.length + 1e-9);
            EXPECT_NEAR(AngleNormalize(b[2] - a[2], -kPi), m.gear * m.curvature * m.length, 1e-9);
        }
    }

    TEST(HybridAStar, OpenYardEndsAtTheGoalPose)
    {
        const Yard     yard;
        const GoalPose goal{.pose = {24, 10, kPi / 2}, .position_tol = 0.3, .heading_tol = 0.09};
        const Result   r = Plan(yard, {5, 10, 0}, goal);
        ASSERT_EQ(r.status, PlanStatus::kSolved);
        ExpectValidPath(yard, r, goal, 0.25);
        EXPECT_GE(r.cost, r.h_start - 1e-9);
    }

    TEST(HybridAStar, AroundAWall)
    {
        const Yard     yard = WallYard();
        const GoalPose goal{.pose = {25, 5, 0}, .position_tol = 0.3, .heading_tol = 0.09};
        const Result   r = Plan(yard, {5, 5, 0}, goal);
        ASSERT_EQ(r.status, PlanStatus::kSolved);
        ExpectValidPath(yard, r, goal, 0.25);
        // It must go over the wall, through the gap above y = 13.
        double top = 0;
        for(const auto& c : r.path)
            top = std::max(top, c[1]);
        EXPECT_GT(top, 13);
    }

    TEST(HybridAStar, SameRunTwice)
    {
        const Yard     yard = WallYard();
        const GoalPose goal{.pose = {25, 5, 0}};
        const Result   a = Plan(yard, {5, 5, 0}, goal), b = Plan(yard, {5, 5, 0}, goal);
        EXPECT_EQ(a.expansions, b.expansions);
        EXPECT_EQ(a.cost, b.cost);
        EXPECT_EQ(a.path.size(), b.path.size());
    }

    TEST(HybridAStar, HeuristicsAreAdmissible)
    {
        // Each bound at the start is no higher than the cost of the path the
        // search finds with no heuristic at all (uniform cost search). The
        // search keeps one pose per cell, so that path is not the optimum;
        // it is still a path, and its cost is an upper bound on the optimum
        // only through cells, so the check is on many queries.
        const Yard yard = WallYard();
        HybridAStarOptions blind;
        blind.reeds_shepp_heuristic = false;
        blind.grid_heuristic        = false;
        blind.analytic_expansion    = false;
        blind.xy_resolution         = 1.0;
        blind.heading_bins          = 36;
        int checked                 = 0;
        for(const auto& [start, goal] : {std::pair{Cfg{5, 5, 0}, Cfg{25, 5, 0}}, {Cfg{5, 16, kPi}, Cfg{25, 16, 0}},
                                         {Cfg{24, 4, kPi / 2}, Cfg{6, 4, -kPi / 2}}, {Cfg{8, 10, 0}, Cfg{8, 10, kPi}}})
        {
            const GoalPose gp{.pose = goal, .position_tol = 0.6, .heading_tol = 0.2};
            const Result   r = Plan(yard, start, gp, blind);
            if(r.status != PlanStatus::kSolved)
                continue;
            ++checked;
            ToyCar        car(yard, start);
            OccupancyGrid grid = GridOf(yard, 0.5);
            HybridAStar<ToyCar> h(car, gp, KinematicCarPrimitives{}, HybridAStarOptions{}, &grid);
            (void)h.Run(Termination{.max_iterations = 0});  // computes the grid's cost to go only
            EXPECT_LE(h.GridHeuristic(start), r.cost) << "grid, from " << start[0] << " " << start[1];
            EXPECT_LE(ReedsSheppConnector(4).Connect(start, goal).Length(), r.cost + 0.6 + 0.2 * 4);
        }
        EXPECT_GE(checked, 3);
    }

    TEST(HybridAStar, AnyHeadingGoalNeedsNoDetour)
    {
        // A goal disc straight ahead, any heading: the car drives straight
        // there. Aiming the shot at heading 0 here once gave a loop with
        // cusps (a goal of heading pi/2 above, below, or behind the car).
        const Yard yard;
        for(const auto& [start, gx, gy] : {std::tuple{Cfg{5, 10, kPi / 2}, 5.0, 17.0}, {Cfg{25, 10, kPi}, 8.0, 10.0}})
        {
            const GoalPose goal{.pose = {gx, gy, 0}, .position_tol = 1.0, .heading_tol = kPi};
            const Result   r = Plan(yard, start, goal);
            ASSERT_EQ(r.status, PlanStatus::kSolved);
            EXPECT_EQ(r.switches, 0);
            const double line = PointDistance(XY(start), {gx, gy});
            EXPECT_LE(r.cost, line + 1e-6);
            EXPECT_LE(r.h_start, r.cost + 1e-9);
            for(const auto& m : r.motions)
                EXPECT_NE(m.gear, -1);  // 0: the start sample
        }
    }

    TEST(HybridAStar, ReversingIsNeededInADeadEnd)
    {
        // A corridor 2.6 m wide, closed at its right end; the car faces the
        // closed end and must come out facing the same way, 8 m back.
        Yard yard;
        yard.w     = 30;
        yard.h     = 12;
        yard.boxes = {{0, 0, 30, 4.7}, {0, 7.3, 30, 12}, {28, 0, 30, 12}};
        const GoalPose goal{.pose = {12, 6, 0}, .position_tol = 0.3, .heading_tol = 0.09};
        HybridAStarOptions forward_only;
        forward_only.reverse = false;
        KinematicCarPrimitives forward{.reverse = false};
        const Result no = Plan(yard, {20, 6, 0}, goal, forward_only, forward);
        EXPECT_EQ(no.status, PlanStatus::kNotSolved);
        const Result yes = Plan(yard, {20, 6, 0}, goal);
        ASSERT_EQ(yes.status, PlanStatus::kSolved);
        ExpectValidPath(yard, yes, goal, 0.25);
        for(std::size_t i = 1; i < yes.motions.size(); ++i)
            EXPECT_EQ(yes.motions[i].gear, -1);
    }

    TEST(HybridAStar, EndsInsideTheRegion)
    {
        // A space 2.6 m wide and 5.5 m deep between two blocks, nose in.
        Yard yard;
        yard.boxes = {{10, 0, 14, 5.5}, {16.6, 0, 20.6, 5.5}};
        GoalPose goal{.pose = {15.3, 2.75, -kPi / 2}, .position_tol = 0.3, .heading_tol = 0.09};
        goal.region = {{14, 0}, {16.6, 0}, {16.6, 5.5}, {14, 5.5}};
        const Result r = Plan(yard, {3, 12, 0}, goal);
        ASSERT_EQ(r.status, PlanStatus::kSolved);
        ExpectValidPath(yard, r, goal, 0.25);
        for(const auto& p : ToyCar::Corners(r.path.back()))
            EXPECT_TRUE(InsideConvex(p, goal.region, 1e-6));
    }

    TEST(HybridAStar, HeuristicsCutExpansions)
    {
        // The max of the two bounds need not expand less than one of them:
        // one pose per cell makes the order of expansion change what is
        // found. benchmarks/hybrid_astar.conf measures it on the lot.
        const Yard     yard = WallYard();
        const GoalPose goal{.pose = {25, 5, 0}};
        HybridAStarOptions none, rs_only, grid_only, both;
        none.reeds_shepp_heuristic = none.grid_heuristic = false;
        rs_only.grid_heuristic          = false;
        grid_only.reeds_shepp_heuristic = false;
        const long n_none = Plan(yard, {5, 5, 0}, goal, none).expansions;
        const long n_rs   = Plan(yard, {5, 5, 0}, goal, rs_only).expansions;
        const long n_grid = Plan(yard, {5, 5, 0}, goal, grid_only).expansions;
        const long n_both = Plan(yard, {5, 5, 0}, goal, both).expansions;
        std::cout << "expansions: none " << n_none << ", Reeds-Shepp " << n_rs << ", grid " << n_grid << ", max "
                  << n_both << "\n";
        // The bound that knows the wall wins here; the Reeds-Shepp bound
        // alone leads the search into the wall and can do worse than none
        // (the analytic expansion still finds the goal).
        EXPECT_LT(2 * n_grid, n_none);
        EXPECT_LT(n_both, n_rs);
    }
}
