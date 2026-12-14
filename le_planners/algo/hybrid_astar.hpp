#pragma once
// Hybrid A* (Dolgov, Thrun, Montemerlo and Diebel 2008, 2010): A* over a grid
// of (x, y, heading) cells, where each cell keeps one continuous pose, the
// cheapest that reached it. Standard library and glog only.
//
//   - Expansion: from a node's pose, drive each motion primitive (an arc of
//     constant curvature, forward or backward); the pose it ends at falls in
//     some cell, and is kept there if it is cheaper than the cell's pose.
//   - Cost: the length driven, more for driving backward, plus penalties for
//     a change of direction, for steering, and for changes of steering.
//   - Heuristic: the larger of two lower bounds: the Reeds-Shepp length to the
//     goal pose (knows the turning radius, not the obstacles) and the length
//     of the shortest path on an occupancy grid (knows the obstacles, not the
//     turning radius).
//   - Analytic expansion: now and then, and at every expansion near the goal,
//     try the Reeds-Shepp path from the node to the goal pose; if it is free,
//     the search ends with it.
//   - Goal: the pose within the tolerances of a GoalPose, with the robot's
//     footprint inside its region (a parking space), if it has one. A goal
//     of any heading (heading_tol = pi, a goal disc) takes the straight line
//     as its first bound, and the shot ends facing to or away from the goal.
//
// One expansion per iteration (BestFirstSearch, best_first.hpp), so the
// viewer steps through the search and a time limit stops it. The search is
// deterministic: it draws no random numbers.
//
// Each cell keeps one pose and a closed cell is never reopened, so Hybrid A*
// is neither complete nor optimal: a finer grid (xy_resolution,
// heading_bins) finds more, at more expansions.

#include "le_planners/algo/anytime.hpp"
#include "le_planners/algo/best_first.hpp"
#include "le_planners/algo/connector.hpp"
#include "le_planners/algo/debug_draw.hpp"
#include "le_planners/algo/occupancy_grid.hpp"
#include "le_planners/algo/reeds_shepp.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <glog/logging.h>

#include <cmath>
#include <concepts>
#include <functional>
#include <numbers>
#include <sstream>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    /// One motion of a car-like robot: an arc of constant curvature (0:
    /// straight), driven forward (gear +1) or backward (gear -1).
    struct CarMotion
    {
        double curvature = 0;
        int    gear      = 0;  ///< 0: none (the start)
        double length    = 0;
    };

    /// The configuration after driving s along motion m from c: an exact arc.
    [[nodiscard]] inline Cfg DriveArc(const Cfg& c, const CarMotion& m, const double s)
    {
        const double d = m.gear < 0 ? -s : s;  // signed distance along the heading
        const double k = m.curvature;
        if(std::abs(k) < 1e-12)
            return {c[0] + d * std::cos(c[2]), c[1] + d * std::sin(c[2]), c[2]};
        const double th = c[2] + k * d;
        return {c[0] + (std::sin(th) - std::sin(c[2])) / k, c[1] - (std::cos(th) - std::cos(c[2])) / k,
                AngleNormalize(th, -std::numbers::pi)};
    }

    /// A Reeds-Shepp path as its arcs, each a CarMotion.
    [[nodiscard]] inline std::vector<CarMotion> ArcsOf(const ReedsSheppConnector::Path& p)
    {
        using Seg = ReedsSheppConnector::Seg;
        std::vector<CarMotion> arcs;
        for(std::size_t i = 0; i < 5 && p.word[i] != Seg::kNop; ++i)
            if(const double len = std::abs(p.seg[i]) * p.rho; len > 1e-9)
                arcs.push_back({p.word[i] == Seg::kL ? 1 / p.rho : p.word[i] == Seg::kR ? -1 / p.rho : 0.0,
                                p.seg[i] < 0 ? -1 : 1, len});
        return arcs;
    }

    /// A Dubins path as its arcs (all forward).
    [[nodiscard]] inline std::vector<CarMotion> ArcsOf(const DubinsConnector::Path& p)
    {
        using Seg = DubinsConnector::Seg;
        std::vector<CarMotion> arcs;
        if(!(p.Length() < kInfinity))
            return arcs;
        for(std::size_t i = 0; i < 3; ++i)
            if(const double len = p.seg[i] * p.rho; len > 1e-9)
                arcs.push_back({p.word[i] == Seg::kL ? 1 / p.rho : p.word[i] == Seg::kR ? -1 / p.rho : 0.0, 1, len});
        return arcs;
    }

    /// What Hybrid A* needs from a set of motion primitives: the motions to
    /// try from a configuration, and where a motion leads. Kinematic arcs
    /// (below), a state lattice, or motions simulated with a dynamic model
    /// fit the same place.
    template <typename P>
    concept MotionPrimitives = requires(const P& p, const Cfg& c, const CarMotion& m, std::vector<CarMotion>& out,
                                        double s) {
        p.Motions(c, out);
        { p.At(c, m, s) } -> std::convertible_to<Cfg>;  ///< the configuration after s in [0, m.length]
    };

    /// Arcs of a car with a minimum turning radius (a kinematic bicycle):
    /// `steer_samples` curvatures from full left to full right, each forward
    /// and (if `reverse`) backward, each `length` long.
    struct KinematicCarPrimitives
    {
        double turning_radius = 4;
        int    steer_samples  = 5;  ///< odd: straight is one of them
        double length         = 1.5;
        bool   reverse        = true;

        void Motions(const Cfg&, std::vector<CarMotion>& out) const
        {
            const int n = std::max(1, steer_samples);
            for(const int gear : {1, -1})
            {
                if(gear < 0 && !reverse)
                    break;
                for(int i = 0; i < n; ++i)
                {
                    const double f = n == 1 ? 0.0 : -1.0 + 2.0 * i / (n - 1);
                    out.push_back({f / turning_radius, gear, length});
                }
            }
        }

        [[nodiscard]] static Cfg At(const Cfg& c, const CarMotion& m, const double s) { return DriveArc(c, m, s); }
    };
    static_assert(MotionPrimitives<KinematicCarPrimitives>);

    /// The cost of a motion after the motion before it (Dolgov et al.):
    /// length, times `reverse` when backward, plus `switch_gear` at a change
    /// of direction, plus `steer` x length x |curvature| x turning_radius
    /// (the fraction of full steering) and `steer_change` x |change of
    /// curvature| x turning_radius. All >= 0, and reverse >= 1, so the length
    /// stays a lower bound and the heuristics stay admissible.
    struct CarCost
    {
        double reverse        = 1.5;
        double switch_gear    = 3.0;
        double steer          = 0.2;
        double steer_change   = 0.5;
        double turning_radius = 4;

        [[nodiscard]] double Of(const CarMotion& before, const CarMotion& m) const
        {
            double c = m.length * (m.gear < 0 ? reverse : 1.0);
            if(before.gear != 0 && before.gear != m.gear)
                c += switch_gear;
            c += steer * m.length * std::abs(m.curvature) * turning_radius;
            if(before.gear != 0)
                c += steer_change * std::abs(m.curvature - before.curvature) * turning_radius;
            return c;
        }
    };

    struct HybridAStarOptions
    {
        double  xy_resolution = 0.5;  ///< cell side
        int     heading_bins  = 72;   ///< 5 degrees
        CarCost cost{};
        double  weight             = 1.0;  ///< f = g + weight h; > 1 is faster, costlier paths
        /// Whether the robot may drive backward. The heuristic and the
        /// analytic expansion use Reeds-Shepp paths if so, Dubins paths if not:
        /// they must not drive in a way the primitives cannot.
        bool    reverse               = true;
        bool    reeds_shepp_heuristic = true;  ///< the turning-radius bound (Reeds-Shepp, or Dubins)
        bool    grid_heuristic        = true;  ///< needs an occupancy grid
        bool    analytic_expansion    = true;
        int     analytic_every        = 10;    ///< try the Reeds-Shepp shot every N expansions ...
        double  analytic_radius       = 10;    ///< ... and at every one within this distance of the goal
        double  check_step            = 0.25;  ///< collision checks along a motion
        /// The primitives and the Reeds-Shepp paths turn about a point this
        /// far behind the robot's configuration point: a car's rear axle. 0:
        /// about the point itself. Collisions, the goal and the solution stay
        /// in the robot's configurations.
        double  pivot_offset          = 0;
        /// A shot to the goal that drives less than this in one direction
        /// between two changes of direction is not taken (a 5 cm back-up is
        /// not a manoeuvre).
        double  min_gear_run          = 0.5;
        bool    stop_at_first_solution = true;
    };

    /// A cell of the search: x, y and heading bins, and (if the search keeps
    /// the two directions apart) the gear.
    struct HybridCell
    {
        int  x = 0, y = 0, heading = 0, gear = 0;
        bool operator==(const HybridCell&) const = default;
    };
    struct HybridCellHash
    {
        std::size_t operator()(const HybridCell& c) const noexcept
        {
            std::size_t h = std::hash<int>{}(c.x);
            for(const int v : {c.y, c.heading, c.gear})
                h ^= std::hash<int>{}(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return h;
        }
    };

    template <Vehicle V, MotionPrimitives Prims = KinematicCarPrimitives>
    class HybridAStar
    {
    public:
        struct NodeData
        {
            Cfg       pose{};
            CarMotion motion{};  ///< from the parent's pose to this one
        };
        using Search = BestFirstSearch<HybridCell, NodeData, HybridCellHash>;

        /// `grid`: the occupancy grid of the grid heuristic (nullptr: none),
        /// blocked where the robot's configuration point cannot be.
        /// `inside_region(c)`: whether the robot's footprint at c lies in the
        /// goal's region (needed when goal.region is not empty).
        HybridAStar(V& vehicle, GoalPose goal, Prims prims, HybridAStarOptions opt, const OccupancyGrid* grid = nullptr,
                    std::function<bool(const Cfg&)> inside_region = {})
            : vehicle_(vehicle), goal_(std::move(goal)), prims_(std::move(prims)), opt_(opt), grid_(grid),
              inside_region_(std::move(inside_region)), rs_(opt.cost.turning_radius),
              dubins_(opt.cost.turning_radius), search_(opt.weight), goal_pivot_(ToPivot(goal_.pose))
        {
        }

        PathTreeObserver observer;

        PlanStatus Run(const Termination& term)
        {
            const Cfg start = ToPivot(vehicle_.GetCfg());
            if(!vehicle_.IsStateValid())
            {
                LOG(ERROR) << "hybrid_astar: the start state is in collision";
                return PlanStatus::kInvalidStart;
            }
            if(!goal_.region.empty() && inside_region_ && !inside_region_(goal_.pose))
                LOG(WARNING) << "hybrid_astar: at the goal pose, the robot is not inside the goal region";
            if(opt_.grid_heuristic && grid_ != nullptr)
                cost_to_go_ = CostToGo(*grid_, XY(goal_.pose));
            debug::Layers({"expanded", "analytic shot", "open"});
            WireSearchHooks();
            search_.Start(CellOf(start, 0), Heuristic(start), NodeData{start, {}});

            TerminationClock clock(term);
            clock_ = &clock;
            while(!clock.Tick())
                if(!Iterate())
                    break;
            clock_ = nullptr;
            LOG(INFO) << "hybrid_astar: " << (Solved() ? "solved" : "not solved") << " after " << search_.Expanded()
                      << " expansions, " << search_.Size() << " nodes";
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        /// One expansion. Returns false when the search is over.
        bool Iterate()
        {
            ++iteration_;
            const int u = search_.Pop();
            if(u == kNone)
            {
                debug::Note("The open list is empty: no path at this resolution.");
                return false;
            }
            const auto& node = search_[u];
            const Cfg   pose = node.data.pose;
            if(debug::Enabled())
                Explain(u);
            if(AtGoal(pose))
            {
                Solve(u, {}, node.g);
                debug::Note("This node is at the goal pose.");
                return !opt_.stop_at_first_solution;
            }
            if(opt_.analytic_expansion && AnalyticDue(pose) && TryAnalytic(u))
                return !opt_.stop_at_first_solution;
            Expand(u);
            if(debug::Enabled() && search_.Expanded() % 250 == 0)
            {
                std::vector<Point2> open;
                search_.ForEachOpen([&](const int i) { open.push_back(XY(ToRobot(search_[i].data.pose))); });
                debug::Points("open", open);
            }
            return true;
        }

        [[nodiscard]] bool              Solved() const { return solved_; }
        [[nodiscard]] double            Cost() const { return best_cost_; }
        [[nodiscard]] const CostTrace&  Trace() const { return trace_; }
        [[nodiscard]] const Search&     GetSearch() const { return search_; }
        [[nodiscard]] long              Expansions() const { return search_.Expanded(); }
        [[nodiscard]] long              AnalyticTries() const { return analytic_tries_; }
        /// The number of collision checks (vehicle states tested).
        [[nodiscard]] long CollisionChecks() const { return checks_; }

        /// The solution, sampled every check_step: configurations, and the
        /// motion (gear and curvature) each sample is on.
        [[nodiscard]] const std::vector<Cfg>&       SolutionCfgs() const { return path_; }
        [[nodiscard]] const std::vector<CarMotion>& SolutionMotions() const { return path_motion_; }

        /// The number of direction switches along the solution.
        [[nodiscard]] int DirectionSwitches() const
        {
            int n = 0, g = 0;
            for(const auto& m : path_motion_)
            {
                if(m.gear != 0 && g != 0 && m.gear != g)
                    ++n;
                if(m.gear != 0)
                    g = m.gear;
            }
            return n;
        }

        /// The heuristic at pivot pose c (exposed for tests): the larger of the two bounds.
        [[nodiscard]] double Heuristic(const Cfg& c) const
        {
            const double rs   = opt_.reeds_shepp_heuristic ? ShotLength(c) : 0.0;
            const double grid = GridHeuristic(c);
            return std::max(rs, grid);
        }

        /// The grid bound alone, at pivot pose c: kInfinity where the grid
        /// has no path. The grid is the robot's configuration point's (its
        /// centre's): the 8-connected grid length overestimates a straight
        /// line by up to 8.24% (22.5 degrees); the ends are off the cells'
        /// centres by up to a half diagonal each; and the centre drives at
        /// most sqrt(1 + (pivot_offset / turning_radius)^2) times as far as
        /// the pivot. All three are taken off.
        [[nodiscard]] double GridHeuristic(const Cfg& c) const
        {
            if(cost_to_go_.empty())
                return 0.0;
            const int cell = grid_->Cell(XY(ToRobot(c)));
            if(cell == kNone)
                return 0.0;
            const double d = cost_to_go_[static_cast<std::size_t>(cell)];
            if(d == kInfinity)
                return kInfinity;
            const double swing = std::hypot(1.0, opt_.pivot_offset / opt_.cost.turning_radius);
            return std::max(0.0, d / kOctileOverEuclid / swing - grid_->Resolution() * std::numbers::sqrt2);
        }

    private:
        static constexpr double kOctileOverEuclid = 1.0823922002923940;  // 1 / cos(22.5 deg)

        /// The robot's configuration when its pivot is at p, and back.
        [[nodiscard]] Cfg ToRobot(const Cfg& p) const
        {
            return {p[0] + opt_.pivot_offset * std::cos(p[2]), p[1] + opt_.pivot_offset * std::sin(p[2]), p[2]};
        }
        [[nodiscard]] Cfg ToPivot(const Cfg& c) const
        {
            return {c[0] - opt_.pivot_offset * std::cos(c[2]), c[1] - opt_.pivot_offset * std::sin(c[2]), c[2]};
        }

        /// A goal that takes any heading (a goal disc): heading_tol of pi.
        [[nodiscard]] bool AnyHeading() const { return goal_.heading_tol >= std::numbers::pi - 1e-9; }

        /// The pivot poses the shot from pivot pose c aims at: the goal pose;
        /// for a goal of any heading, the goal facing along the line from the
        /// robot to it, and (when it reverses) facing away, to back straight in.
        [[nodiscard]] std::vector<Cfg> ShotTargets(const Cfg& c) const
        {
            if(!AnyHeading())
                return {goal_pivot_};
            const Cfg    r = ToRobot(c);
            const double b = std::atan2(goal_.pose[1] - r[1], goal_.pose[0] - r[0]);
            std::vector<Cfg> t{ToPivot({goal_.pose[0], goal_.pose[1], b})};
            if(opt_.reverse)
                t.push_back(ToPivot({goal_.pose[0], goal_.pose[1], AngleNormalize(b + std::numbers::pi, -std::numbers::pi)}));
            return t;
        }

        /// The length of the shortest path to the goal pose, without
        /// obstacles. For a goal of any heading, the straight line from the
        /// robot's centre to the goal disc, divided by how much farther the
        /// centre can drive than the pivot: the Reeds-Shepp length to one
        /// heading would overestimate.
        [[nodiscard]] double ShotLength(const Cfg& c) const
        {
            if(AnyHeading())
                return std::max(0.0, PointDistance(XY(ToRobot(c)), XY(goal_.pose)) - goal_.position_tol) /
                       std::hypot(1.0, opt_.pivot_offset / opt_.cost.turning_radius);
            return opt_.reverse ? rs_.Connect(c, goal_pivot_).Length() : dubins_.Connect(c, goal_pivot_).Length();
        }
        /// The candidate paths to the goal pose, as arcs: every Reeds-Shepp
        /// word (the shortest is not always the cheapest: a tiny cusp costs a
        /// gear switch), or the Dubins path.
        [[nodiscard]] std::vector<std::vector<CarMotion>> Shots(const Cfg& c) const
        {
            std::vector<std::vector<CarMotion>> shots;
            for(const Cfg& target : ShotTargets(c))
                if(opt_.reverse)
                    for(const auto& p : rs_.ConnectAll(c, target))
                        shots.push_back(ArcsOf(p));
                else
                    shots.push_back(ArcsOf(dubins_.Connect(c, target)));
            return shots;
        }
        /// Samples every check_step (or less) along arcs driven from c: each
        /// configuration with the arc it is on. The start is not included.
        void Sample(Cfg c, const std::vector<CarMotion>& arcs, std::vector<Cfg>& cfgs,
                    std::vector<CarMotion>* motions = nullptr) const
        {
            for(const auto& m : arcs)
            {
                const int n = std::max(1, static_cast<int>(std::ceil(m.length / opt_.check_step)));
                for(int i = 1; i <= n; ++i)
                {
                    cfgs.push_back(DriveArc(c, m, m.length * i / n));
                    if(motions)
                        motions->push_back(m);
                }
                c = DriveArc(c, m, m.length);
            }
        }

        void WireSearchHooks()
        {
            search_.observer.on_added = [this](const Search& s, const int id)
            {
                if(observer.on_edge_added && s[id].parent != kNone)
                    observer.on_edge_added(EdgePoints(s[s[id].parent].data.pose, s[id].data.motion));
            };
            search_.observer.on_improved = [this](const Search& s, const int id, const int old_parent, const NodeData& old)
            {
                if(observer.on_edge_removed && old_parent != kNone)
                    observer.on_edge_removed(XY(ToRobot(s[old_parent].data.pose)), XY(ToRobot(old.pose)));
                if(observer.on_edge_added && s[id].parent != kNone)
                    observer.on_edge_added(EdgePoints(s[s[id].parent].data.pose, s[id].data.motion));
            };
        }

        [[nodiscard]] std::vector<Point2> EdgePoints(const Cfg& from, const CarMotion& m) const
        {
            std::vector<Point2> pts;
            const int           n = std::max(2, static_cast<int>(std::ceil(m.length / 0.3)));
            for(int i = 0; i <= n; ++i)
                pts.push_back(XY(ToRobot(prims_.At(from, m, m.length * i / n))));
            pts.back() = XY(ToRobot(prims_.At(from, m, m.length)));
            return pts;
        }

        [[nodiscard]] HybridCell CellOf(const Cfg& c, const int /*gear*/) const
        {
            const double th = AngleNormalize(c[2], 0);
            int          hb = static_cast<int>(std::floor(th / (2 * std::numbers::pi) * opt_.heading_bins));
            hb              = std::clamp(hb, 0, opt_.heading_bins - 1);
            return {static_cast<int>(std::floor(c[0] / opt_.xy_resolution)),
                    static_cast<int>(std::floor(c[1] / opt_.xy_resolution)), hb, 0};
        }

        /// Whether the robot is free when its pivot is at p.
        [[nodiscard]] bool Valid(const Cfg& p)
        {
            ++checks_;
            vehicle_.SetStateFromCfg(ToRobot(p));
            return vehicle_.IsStateValid();
        }

        [[nodiscard]] bool AtGoal(const Cfg& p) const
        {
            const Cfg c = ToRobot(p);
            if(PointDistance(XY(c), XY(goal_.pose)) > goal_.position_tol)
                return false;
            if(std::abs(AngleNormalize(c[2] - goal_.pose[2], -std::numbers::pi)) > goal_.heading_tol)
                return false;
            return goal_.region.empty() || !inside_region_ || inside_region_(c);
        }

        [[nodiscard]] bool AnalyticDue(const Cfg& p) const
        {
            return PointDistance(XY(p), XY(goal_pivot_)) <= opt_.analytic_radius ||
                   search_.Expanded() % std::max(1, opt_.analytic_every) == 0;
        }

        /// The cheapest free path from node u to the goal pose, among the
        /// Reeds-Shepp words (or the Dubins path when the robot does not
        /// reverse), if one is free.
        bool TryAnalytic(const int u)
        {
            ++analytic_tries_;
            const Cfg  from   = search_[u].data.pose;
            const auto before = search_[u].data.motion;
            std::vector<std::pair<double, std::vector<CarMotion>>> shots;
            for(auto& arcs : Shots(from))
            {
                if(arcs.empty() || HasShortGearRun(arcs))
                    continue;
                double    cost = 0;
                CarMotion b    = before;
                for(const auto& m : arcs)
                {
                    cost += opt_.cost.Of(b, m);
                    b = m;
                }
                shots.emplace_back(cost, std::move(arcs));
            }
            std::stable_sort(shots.begin(), shots.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
            for(std::size_t k = 0; k < shots.size() && k < kShotsTried; ++k)
            {
                std::vector<Cfg> cfgs;
                Sample(from, shots[k].second, cfgs);
                bool        free  = true;
                std::size_t until = 0;
                for(; until < cfgs.size() && free; ++until)
                    free = Valid(cfgs[until]);
                if(debug::Enabled() && (free || k == 0))
                {
                    std::vector<Point2> drawn{XY(ToRobot(from))};
                    for(std::size_t i = 0; i < until; ++i)
                        drawn.push_back(XY(ToRobot(cfgs[i])));
                    debug::Path("analytic shot", drawn);
                    debug::Value("analytic shot", free ? "free: it reaches the goal" : "blocked");
                }
                if(free)
                {
                    Solve(u, shots[k].second, search_[u].g + shots[k].first);
                    debug::Note("A shot from this node to the goal pose is free: the search ends.");
                    return true;
                }
            }
            return false;
        }

        /// True if a run of arcs in one direction, with a change of direction
        /// after it, is shorter than min_gear_run.
        [[nodiscard]] bool HasShortGearRun(const std::vector<CarMotion>& arcs) const
        {
            double run = 0;
            for(std::size_t i = 0; i < arcs.size(); ++i)
            {
                run += arcs[i].length;
                const bool last_of_run = i + 1 == arcs.size() || arcs[i + 1].gear != arcs[i].gear;
                if(last_of_run)
                {
                    if(i + 1 < arcs.size() && run < opt_.min_gear_run)
                        return true;
                    if(i + 1 == arcs.size() && i > 0 && run < opt_.min_gear_run && arcs.size() > 1 &&
                       arcs[i - 1].gear != arcs[i].gear)
                        return true;
                    run = 0;
                }
            }
            return false;
        }

        /// The analytic expansion tries at most this many shots, cheapest first.
        static constexpr std::size_t kShotsTried = 4;

        void Expand(const int u)
        {
            const Cfg       from   = search_[u].data.pose;
            const CarMotion before = search_[u].data.motion;
            const double    g      = search_[u].g;
            motions_.clear();
            prims_.Motions(from, motions_);
            for(const auto& m : motions_)
            {
                const int n    = std::max(1, static_cast<int>(std::ceil(m.length / opt_.check_step)));
                bool      free = true;
                for(int i = 1; i <= n && free; ++i)
                    free = Valid(prims_.At(from, m, m.length * i / n));
                if(!free)
                    continue;
                const Cfg    to = prims_.At(from, m, m.length);
                const double h  = Heuristic(to);
                if(h == kInfinity)
                    continue;
                (void)search_.Offer(CellOf(to, m.gear), u, g + opt_.cost.Of(before, m), h, NodeData{to, m});
            }
        }

        void Solve(const int u, const std::vector<CarMotion>& tail, const double cost)
        {
            if(!(cost < best_cost_))
                return;
            solved_    = true;
            best_cost_ = cost;
            path_.clear();
            path_motion_.clear();
            const auto nodes = search_.PathTo(u);
            path_.push_back(search_[nodes.front()].data.pose);
            path_motion_.push_back({});
            for(std::size_t k = 1; k < nodes.size(); ++k)
                Sample(search_[nodes[k - 1]].data.pose, {search_[nodes[k]].data.motion}, path_, &path_motion_);
            Sample(search_[u].data.pose, tail, path_, &path_motion_);
            for(auto& c : path_)
                c = ToRobot(c);
            trace_.Improve(clock_ ? clock_->ElapsedSeconds() : 0, iteration_, cost);
            if(observer.on_solution_improved)
            {
                std::vector<Point2> pts;
                for(const auto& c : path_)
                    pts.push_back(XY(c));
                observer.on_solution_improved(pts, cost);
            }
        }

        /// What the viewer shows for the expanded node.
        void Explain(const int u) const
        {
            const auto& n = search_[u];
            debug::Point("expanded", XY(ToRobot(n.data.pose)));
            debug::Value("node", u);
            debug::Value("g", n.g);
            debug::Value("h", n.h);
            debug::Value(opt_.reverse ? "h Reeds-Shepp" : "h Dubins", opt_.reeds_shepp_heuristic ? ShotLength(n.data.pose) : 0.0);
            debug::Value("h grid", GridHeuristic(n.data.pose));
            debug::Value("gear", n.data.motion.gear < 0 ? "backward" : n.data.motion.gear > 0 ? "forward" : "start");
            std::ostringstream note;
            note.precision(3);
            const Cfg c = ToRobot(n.data.pose);
            note << "Expanded node " << u << " at (" << c[0] << ", " << c[1] << ", " << c[2] * 180 / std::numbers::pi
                 << " deg): g " << n.g << ", h " << n.h << ".";
            debug::Note(note.str());
        }

        V&                              vehicle_;
        GoalPose                        goal_;
        Prims                           prims_;
        HybridAStarOptions              opt_;
        const OccupancyGrid*            grid_;
        std::function<bool(const Cfg&)> inside_region_;
        ReedsSheppConnector             rs_;
        DubinsConnector                 dubins_;
        Search                          search_;
        Cfg                             goal_pivot_;  ///< the goal pose of the pivot
        std::vector<double>             cost_to_go_;
        std::vector<CarMotion>          motions_;
        bool                            solved_    = false;
        double                          best_cost_ = kInfinity;
        std::vector<Cfg>                path_;
        std::vector<CarMotion>          path_motion_;
        CostTrace                       trace_;
        long                            iteration_      = 0;
        long                            analytic_tries_ = 0;
        long                            checks_         = 0;
        const TerminationClock*         clock_          = nullptr;
    };
}
