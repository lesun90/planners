#pragma once
// HSL-RRT* (Le, Liu, Jin, Zhang & Zhang, "Historical Improvement Optimal
// Motion Planning with Model Predictive Trajectory Optimization for On-road
// Autonomous Vehicle", IECON 2019 [IECON19]): the path planner of the paper,
// section III. Its speed planner (section IV) is not here.
//
// The car plans again and again while it drives. Each planning cycle grows an
// RRT* tree in SL coordinates (frenet.hpp), where the road is straight:
//   1. the root is the car;
//   2. Historical data: the nodes of the last cycle's solution are added
//      first, in order, each checked again against the obstacles seen now;
//   3. random samples follow, around the lane's centre. Edges are quintics
//      l(s) (quintic.hpp), so a path has no jump in curvature;
//   4. the cheapest node past the goal line gives the solution.
// Then the car drives the first metres of the solution, sees further, and the
// next cycle starts. The result is the path it drove, without speeds.
//
// Every edge goes forward along the road. So parents lie behind a node,
// rewired neighbours lie ahead of it, and the tree cannot get a cycle.
//
// What the paper leaves open, and the choices here, are listed in
// docs/planners/hsl_rrt_star.md. Standard library and glog.

#include "le_planners/algo/anytime.hpp"
#include "le_planners/algo/debug_draw.hpp"
#include "le_planners/algo/frenet.hpp"
#include "le_planners/algo/quintic.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/tree.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct HslRrtStarOptions
    {
        // The planning cycles, in metres along the road.
        double range         = 50;   ///< a cycle plans this far ahead of the car
        double goal_distance = 40;   ///< a solution must get this far (the paper's "distance s")
        double drive         = 5;    ///< the car drives this far between two cycles
        int    cycle_iterations = 200;  ///< samples in a cycle
        double cycle_seconds    = 0;    ///< > 0: also end a cycle after this time (the paper: 0.03)
        int    max_stalls       = 20;   ///< give up after this many cycles in a row without a solution
        bool   use_history      = true; ///< false: every cycle starts from nothing

        // The tree.
        double neighbor_radius  = 0;     ///< in SL; 0: half of `range`, as in the paper
        double lateral_variance = 0;     ///< of a sample's l, in m^2; 0: half the lane width, as in the paper
        double goal_bias        = 0.05;  ///< share of samples at the end of the range (or at the stop)
        double min_edge         = 3;     ///< shortest edge to or from a sample, along s

        // A valid curve.
        double max_curvature = 0.2;   ///< 1 / turning radius
        double margin        = 0.2;   ///< the car stays this far from every obstacle
        double check_step    = 0.5;   ///< along s, between checks of a curve
        double half_length   = 2.0;   ///< of the car's footprint about its configuration point
        double half_width    = 0.95;

        // The cost of a curve: integrals along s (equation 2).
        double w_length   = 1;     ///< its length
        double w_smooth   = 100;   ///< l''(s)^2: how fast it changes its direction across the road
        double w_obstacle = 5;     ///< (1 - clearance / safe_distance)^2 where an obstacle is closer than that
        double w_lane     = 0.1;   ///< (l - centre of the lane)^2
        double safe_distance = 1.5;

        double output_step = 0.5;  ///< spacing of the configurations of Solution()
    };

    /// What the car knows of the obstacles.
    struct HslSensing
    {
        /// Distance from the car's footprint at a configuration to the closest
        /// obstacle seen so far: at most 0 on contact, exact up to safe_distance.
        std::function<double(const Cfg&)> clearance = [](const Cfg&) { return kInfinity; };
        /// Optional: a cycle starts with the car at `s`; look for obstacles from there.
        std::function<void(double s)> look;
    };

    /// What a run did, over its planning cycles.
    struct HslStats
    {
        long   cycles           = 0;
        long   stalls           = 0;  ///< cycles that found no solution: the car waited
        long   history_kept     = 0;
        long   history_rejected = 0;
        long   vertices         = 0;
        long   rewired          = 0;
        double seconds_total    = 0;  ///< planning time of the finished cycles
        double seconds_max      = 0;
        double driven_cost      = 0;  ///< equation 2 over the path driven
        double change_sum       = 0;  ///< see MeanPathChange
        long   change_count     = 0;

        /// How far, on average, a cycle's solution lies from the one before
        /// it, across the road, where they overlap (metres).
        [[nodiscard]] double MeanPathChange() const { return change_count > 0 ? change_sum / static_cast<double>(change_count) : 0; }
    };

    class HslRrtStar
    {
    public:
        /// A node of the path tree, beside its TreeVertex: where it is in SL
        /// and the curve from its parent.
        struct Node
        {
            SlState              sl{};
            ReferenceLine::Point ref{};
            Quintic              curve;
            double               penalty = 0;  ///< obstacle cost per metre at the node
        };

        HslRrtStar(Road road, HslSensing sensing, HslRrtStarOptions opt = {})
            : road_(std::move(road)), sensing_(std::move(sensing)), opt_(opt), car_(road_.start)
        {
            if(opt_.neighbor_radius <= 0)
                opt_.neighbor_radius = 0.5 * opt_.range;
            if(opt_.lateral_variance <= 0)
                opt_.lateral_variance = 0.5 * road_.lane_width;
            const int n = static_cast<int>(std::ceil(road_.goal_s / opt_.check_step)) + 1;
            for(int k = 0; k <= n; ++k)
                grid_.push_back(road_.line.At(k * opt_.check_step));
        }

        /// Plans and drives, cycle after cycle, until the car is at the goal
        /// or the termination condition. An iteration is one sample, or the
        /// start of a cycle (its history).
        PlanStatus Run(const Termination& term, Rng& rng)
        {
            debug::Layers({"car", "goal line", "history kept", "history rejected", "new node", "dropped sample"});
            if(sensing_.look)
                sensing_.look(car_.s);
            if(!OnRoad(car_, road_.line.At(car_.s)) || sensing_.clearance(ToCfg(car_)) <= 0)
            {
                LOG(ERROR) << "hsl_rrt_star: the start state is in collision or off the road";
                return PlanStatus::kInvalidStart;
            }
            driven_ = {road_.line.ToCartesian(car_)};
            TerminationClock clock(term);
            int              stalls = 0;
            while(!arrived_ && stalls < opt_.max_stalls && !clock.Tick())
            {
                const double begin = clock.ElapsedSeconds();
                BeginCycle();
                for(int i = 0; i < opt_.cycle_iterations; ++i)
                {
                    if(opt_.cycle_seconds > 0 && clock.ElapsedSeconds() - begin >= opt_.cycle_seconds)
                        break;
                    if(clock.Tick())
                        return Report(PlanStatus::kNotSolved);
                    Iterate(rng);
                }
                const double seconds = clock.ElapsedSeconds() - begin;
                stats_.seconds_total += seconds;
                stats_.seconds_max = std::max(stats_.seconds_max, seconds);
                stalls             = FinishCycle() ? 0 : stalls + 1;
            }
            return Report(arrived_ ? PlanStatus::kSolved : stalls > 0 ? PlanStatus::kFailed : PlanStatus::kNotSolved);
        }

        /// Starts a cycle: a new tree from the car, then the history (the
        /// nodes of the last solution that the car has not passed).
        void BeginCycle()
        {
            ++stats_.cycles;
            if(sensing_.look)
                sensing_.look(car_.s);
            ClearTree();
            // The goal line; or, once it is close enough, the goal itself.
            final_     = car_.s + opt_.goal_distance >= road_.goal_s;
            range_end_ = std::min(car_.s + opt_.range, road_.goal_s);
            goal_line_ = final_ ? road_.goal_s - kGoalTolerance : car_.s + opt_.goal_distance;

            Node root{.sl = car_, .ref = road_.line.At(car_.s), .curve = {}, .penalty = 0};
            root.penalty = Penalty(sensing_.clearance(ReferenceLine::ToCartesian(root.ref, root.sl).cfg));
            AddNode(std::move(root), kNone, 0);

            std::vector<Point2> kept, rejected;
            if(opt_.use_history)
                for(const SlState& h : history_)
                {
                    if(h.s <= car_.s + kMinGap)
                        continue;  // the car has passed it
                    (Extend(h, kMinGap) != kNone ? kept : rejected).push_back(XY(ToCfg(h)));
                }
            stats_.history_kept += static_cast<long>(kept.size());
            stats_.history_rejected += static_cast<long>(rejected.size());
            if(debug::Enabled())
            {
                debug::Context("cycle", stats_.cycles);
                debug::Context("car at s", car_.s);
                debug::Context("cost of the solution", Solved() ? std::to_string(tree_[best_].g_cost) : std::string("none yet"));
                debug::Points("history kept", kept);
                debug::Points("history rejected", rejected);
                debug::Note("Cycle " + std::to_string(stats_.cycles) + " starts from the car. The last solution: " +
                            std::to_string(kept.size()) + " nodes kept, " + std::to_string(rejected.size()) + " rejected.");
                ShowCar();
            }
        }

        /// One sample (Algorithm 2 of the paper).
        void Iterate(Rng& rng)
        {
            bool          goal = false;
            const SlState x    = Sample(rng, goal);
            const double  before = BestCost();
            const long    rewired = stats_.rewired;
            const int     vid  = Extend(x, opt_.min_edge);
            if(!debug::Enabled())
                return;
            ShowCar();
            const Point2 at = XY(ToCfg(x));
            if(vid == kNone)
            {
                debug::Point("dropped sample", at);
                debug::Note("No valid curve reaches the sample: dropped.");
                return;
            }
            debug::Point("new node", at);
            std::ostringstream note;
            note.precision(4);
            note << (goal ? "Sample at the goal: node " : "New node ") << vid << ", its parent " << tree_[vid].parent << ".";
            if(stats_.rewired > rewired)
                note << " " << stats_.rewired - rewired << " nodes ahead are cheaper through it: rewired.";
            if(BestCost() < before)
            {
                note << (std::isfinite(before) ? " Better solution: cost " : " First solution: cost ") << BestCost() << ".";
                debug::Context("cost of the solution", BestCost());
            }
            debug::Note(note.str());
            debug::Value("cost to come", tree_[vid].g_cost);
        }

        /// Ends a cycle: the solution becomes the history, and the car drives
        /// its first metres. False if there is no solution: the car waits, and
        /// the history stays.
        bool FinishCycle()
        {
            if(!Solved())
            {
                ++stats_.stalls;
                return false;
            }
            std::vector<SlState> nodes;
            std::vector<Quintic> curves;
            for(const int i : tree_.PathTo(best_))
            {
                nodes.push_back(nodes_[Index(i)].sl);
                if(tree_[i].parent != kNone)
                    curves.push_back(nodes_[Index(i)].curve);
            }
            for(double s = car_.s; !plan_.empty() && s < std::min(plan_.back().End(), curves.back().End()); s += opt_.check_step)
            {
                stats_.change_sum += std::abs(On(curves, s).l - On(plan_, s).l);
                ++stats_.change_count;
            }
            history_ = std::move(nodes);
            plan_    = std::move(curves);

            double to = car_.s + opt_.drive;
            if(final_ && plan_.back().End() - to < 2 * opt_.min_edge)
            {
                to       = plan_.back().End();  // too little is left to plan again
                arrived_ = true;
            }
            Drive(to);
            return true;
        }

        [[nodiscard]] bool   Arrived() const { return arrived_; }
        /// The current cycle has a solution.
        [[nodiscard]] bool   Solved() const { return best_ != kNone; }
        [[nodiscard]] double BestCost() const { return Solved() ? tree_[best_].g_cost : kInfinity; }
        [[nodiscard]] int    BestVertex() const { return best_; }
        [[nodiscard]] const Tree&              GetTree() const { return tree_; }
        [[nodiscard]] const std::vector<Node>& Nodes() const { return nodes_; }
        [[nodiscard]] const SlState&           Car() const { return car_; }
        [[nodiscard]] const std::vector<SlState>& History() const { return history_; }
        [[nodiscard]] const std::vector<Quintic>& Plan() const { return plan_; }  ///< the last cycle's solution
        [[nodiscard]] const HslStats&             Stats() const { return stats_; }
        [[nodiscard]] const Road&                 GetRoad() const { return road_; }
        [[nodiscard]] const HslRrtStarOptions&    Options() const { return opt_; }

        /// The path the car has driven, a point every output_step.
        [[nodiscard]] const std::vector<PathPoint>& Driven() const { return driven_; }

        /// The valid curve from `a` to `b` and its cost, if there is one.
        [[nodiscard]] std::optional<std::pair<Quintic, double>> Connect(const SlState& a, const SlState& b) const
        {
            const std::optional<Node> na = MakeNode(a, false), nb = MakeNode(b, true);
            if(!na || !nb || b.s - a.s < kMinGap)
                return std::nullopt;
            const Quintic q(a, b);
            const double  open = OpenCost(q, *na, *nb);
            const double  obs  = std::isfinite(open) ? ObstacleCost(q, *na, *nb) : kInfinity;
            if(!std::isfinite(obs))
                return std::nullopt;
            return std::pair{q, open + obs};
        }

        PathTreeObserver observer;

    private:
        static constexpr double kMinGap        = 1e-3;  // along s, between history nodes
        static constexpr double kGoalTolerance = 1.0;   // the goal line, where no stop is asked

        [[nodiscard]] static std::size_t Index(const int i) { return static_cast<std::size_t>(i); }
        [[nodiscard]] Cfg ToCfg(const SlState& x) const { return road_.line.ToCartesian(x).cfg; }

        /// Algorithm 1, line 7: s uniform, l normal about the lane's centre,
        /// the derivatives 0. `goal`: a sample at the end of the range.
        [[nodiscard]] SlState Sample(Rng& rng, bool& goal) const
        {
            const bool at_end = UniformReal(rng) < opt_.goal_bias;
            goal              = at_end && !HasGoalNode();
            if(goal)
                return GoalState();
            SlState x;
            x.s = UniformReal(rng, std::min(car_.s + opt_.min_edge, range_end_), range_end_);
            const double lo = road_.right + opt_.half_width, hi = road_.left - opt_.half_width;
            for(int i = 0; i < 20; ++i)
            {
                x.l = Normal(rng, road_.target_l, std::sqrt(opt_.lateral_variance));
                if(x.l >= lo && x.l <= hi)
                    return x;
            }
            x.l = std::clamp(x.l, lo, hi);
            return x;
        }

        [[nodiscard]] SlState GoalState() const
        {
            return {.s = range_end_, .l = final_ && road_.stop ? road_.stop_l : road_.target_l};
        }
        /// The goal sample is in the tree already: rewiring improves it.
        [[nodiscard]] bool HasGoalNode() const { return has_goal_node_; }
        [[nodiscard]] static bool Same(const SlState& a, const SlState& b)
        {
            return std::abs(a.s - b.s) < 1e-6 && std::abs(a.l - b.l) < 1e-6 && std::abs(a.dl - b.dl) < 1e-6;
        }
        [[nodiscard]] bool IsGoal(const SlState& x) const
        {
            return final_ && road_.stop ? Same(x, GoalState()) : x.s >= goal_line_;
        }

        /// Algorithm 2: joins `x` to the tree through its cheapest parent,
        /// then rewires the neighbours ahead of it. Returns kNone if no valid
        /// curve reaches it.
        int Extend(const SlState& x, const double min_gap)
        {
            std::optional<Node> made = MakeNode(x, true);
            if(!made)
                return kNone;
            Node& node = *made;

            // Neighbours, as (a lower bound on the cost through it, id, curve).
            struct Candidate
            {
                double  cost;
                int     id;
                Quintic curve;
            };
            std::vector<Candidate> behind;
            std::vector<int>       ahead;
            for(int i = 0; i < tree_.Size(); ++i)
            {
                const Node& q = nodes_[Index(i)];
                if(std::hypot(x.s - q.sl.s, x.l - q.sl.l) > opt_.neighbor_radius)
                    continue;
                if(x.s - q.sl.s >= min_gap)
                {
                    const Quintic curve(q.sl, x);
                    if(const double c = OpenCost(curve, q, node); std::isfinite(c))
                        behind.push_back({tree_[i].g_cost + c, i, curve});
                }
                else if(q.sl.s - x.s >= min_gap)
                    ahead.push_back(i);
            }

            // ConnectToParent. The obstacles are checked last: they cost the most time.
            std::sort(behind.begin(), behind.end(),
                      [](const Candidate& a, const Candidate& b) { return std::pair{a.cost, a.id} < std::pair{b.cost, b.id}; });
            int    parent = kNone;
            double g      = kInfinity;
            for(const Candidate& c : behind)
            {
                if(c.cost >= g)
                    break;  // sorted: no cheaper one follows
                const double cost = c.cost + ObstacleCost(c.curve, nodes_[Index(c.id)], node);
                if(cost < g)
                {
                    g          = cost;
                    parent     = c.id;
                    node.curve = c.curve;
                }
            }
            if(parent == kNone)
                return kNone;
            const int vid = AddNode(std::move(node), parent, g - tree_[parent].g_cost);

            // Rewire.
            int rewired = 0;
            for(const int i : ahead)
            {
                const Quintic curve(x, nodes_[Index(i)].sl);
                double        c = tree_[vid].g_cost + OpenCost(curve, nodes_[Index(vid)], nodes_[Index(i)]);
                if(c >= tree_[i].g_cost - kEpsilon)
                    continue;
                c += ObstacleCost(curve, nodes_[Index(vid)], nodes_[Index(i)]);
                if(c >= tree_[i].g_cost - kEpsilon)
                    continue;
                if(observer.on_edge_removed)
                    observer.on_edge_removed(XY(tree_[tree_[i].parent].cfg), XY(tree_[i].cfg));
                Reparent(tree_, children_, i, vid, c - tree_[vid].g_cost);
                nodes_[Index(i)].curve = curve;
                if(observer.on_edge_added)
                    observer.on_edge_added(Points(curve, curve.Start(), curve.End()));
                ++rewired;
            }
            stats_.rewired += rewired;
            if(rewired > 0 || IsGoal(x))
                UpdateBest();
            return vid;
        }

        /// A node at `x`, without a parent. `check`: nullopt if the car may
        /// not be there.
        [[nodiscard]] std::optional<Node> MakeNode(const SlState& x, const bool check) const
        {
            Node n{.sl = x, .ref = road_.line.At(x.s), .curve = {}, .penalty = 0};
            if(check && !OnRoad(x, n.ref))
                return std::nullopt;
            const double d = sensing_.clearance(ReferenceLine::ToCartesian(n.ref, x).cfg);
            if(check && d < opt_.margin)
                return std::nullopt;
            n.penalty = Penalty(d);
            return n;
        }

        int AddNode(Node node, const int parent, const double edge_cost)
        {
            TreeVertex v;
            v.cfg    = ReferenceLine::ToCartesian(node.ref, node.sl).cfg;
            v.parent = parent;
            v.time   = parent >= 0 ? tree_[parent].time + 1 : 0;
            v.g_cost = parent >= 0 ? tree_[parent].g_cost + edge_cost : 0;
            tree_.vertices.push_back(std::move(v));
            const int vid = tree_.Size() - 1;
            children_.Add(parent, vid);
            if(parent != kNone)
            {
                if(observer.on_edge_added)
                    observer.on_edge_added(Points(node.curve, node.curve.Start(), node.curve.End()));
                if(IsGoal(node.sl))
                    goals_.push_back(vid);
                has_goal_node_ = has_goal_node_ || Same(node.sl, GoalState());
            }
            nodes_.push_back(std::move(node));
            ++stats_.vertices;
            return vid;
        }

        void ClearTree()
        {
            if(observer.on_edge_removed)
                for(const TreeVertex& v : tree_.vertices)
                    if(v.parent != kNone)
                        observer.on_edge_removed(XY(tree_[v.parent].cfg), XY(v.cfg));
            tree_     = {};
            children_ = {};
            nodes_.clear();
            goals_.clear();
            has_goal_node_ = false;
            best_          = kNone;
            shown_cost_    = kInfinity;
        }

        /// The cheapest node past the goal line.
        void UpdateBest()
        {
            for(const int g : goals_)
                if(best_ == kNone || tree_[g].g_cost < tree_[best_].g_cost)
                    best_ = g;
            if(!Solved() || BestCost() >= shown_cost_ - 1e-9)
                return;
            shown_cost_ = BestCost();
            if(!observer.on_solution_improved)
                return;
            std::vector<Point2> pts;
            for(const PathPoint& p : driven_)
                pts.push_back(XY(p.cfg));
            for(const int i : tree_.PathTo(best_))
                if(tree_[i].parent != kNone)
                {
                    const Quintic& q = nodes_[Index(i)].curve;
                    const auto     e = Points(q, q.Start(), q.End());
                    pts.insert(pts.end(), e.begin() + 1, e.end());
                }
            observer.on_solution_improved(pts, BestCost());
        }

        // ---- curves --------------------------------------------------------

        [[nodiscard]] double Penalty(const double clearance) const
        {
            const double u = 1 - std::max(0.0, clearance) / opt_.safe_distance;
            return u > 0 ? u * u : 0;
        }

        /// The footprint is between the edges of the road.
        [[nodiscard]] bool OnRoad(const SlState& x, const ReferenceLine::Point& r) const
        {
            const double q = 1 - r.kappa * x.l;
            if(q < 0.1)
                return false;
            const double h    = std::hypot(q, x.dl);
            const double half = opt_.half_width * q / h + opt_.half_length * std::abs(x.dl) / h;
            return x.l - half >= road_.right && x.l + half <= road_.left;
        }

        /// Calls f(state, point of the line, ds) at the curve's points: its
        /// ends and the multiples of check_step between them. ds is the length
        /// the point stands for (trapezoidal rule). These points do not move
        /// when the car drives on, so a curve that was valid stays so until a
        /// new obstacle is seen. Stops when f returns false.
        template <typename F>
        bool Walk(const Quintic& q, const ReferenceLine::Point& first, const ReferenceLine::Point& last, F&& f) const
        {
            const double a = q.Start(), b = q.End(), h = opt_.check_step;
            int          k    = static_cast<int>(std::floor(a / h + 1e-9)) + 1;
            double       prev = a, s = a;
            const ReferenceLine::Point* r = &first;
            while(true)
            {
                const double grid = k * h;
                const double next = s >= b ? b : grid < b - 1e-9 ? grid : b;
                if(!f(q.At(s), *r, 0.5 * (next - prev)))
                    return false;
                if(s >= b)
                    return true;
                prev = s;
                s    = next;
                r    = next < b ? &grid_[static_cast<std::size_t>(k)] : &last;
                ++k;
            }
        }

        /// The cost of a curve but for its obstacles; kInfinity if it leaves
        /// the road or turns too sharply (its start is not checked: the car,
        /// or a node, is there).
        [[nodiscard]] double OpenCost(const Quintic& q, const Node& a, const Node& b) const
        {
            double     cost = 0;
            const bool ok   = Walk(q, a.ref, b.ref,
                                   [&](const SlState& x, const ReferenceLine::Point& r, const double ds)
                                   {
                                       if(x.s > q.Start() &&
                                          (!OnRoad(x, r) ||
                                           std::abs(ReferenceLine::ToCartesian(r, x).curvature) > opt_.max_curvature))
                                           return false;
                                       const double off = x.l - road_.target_l;
                                       cost += ds * (opt_.w_length * std::hypot(1 - r.kappa * x.l, x.dl) +
                                                     opt_.w_smooth * x.ddl * x.ddl + opt_.w_lane * off * off);
                                       return true;
                                   });
            return ok ? cost : kInfinity;
        }

        /// The obstacle cost of a curve; kInfinity if it comes closer than the margin.
        [[nodiscard]] double ObstacleCost(const Quintic& q, const Node& a, const Node& b) const
        {
            double     cost = 0;
            const bool ok   = Walk(q, a.ref, b.ref,
                                   [&](const SlState& x, const ReferenceLine::Point& r, const double ds)
                                   {
                                       double penalty = x.s <= q.Start() ? a.penalty : b.penalty;
                                       if(x.s > q.Start() && x.s < q.End())
                                       {
                                           const double d = sensing_.clearance(ReferenceLine::ToCartesian(r, x).cfg);
                                           if(d < opt_.margin)
                                               return false;
                                           penalty = Penalty(d);
                                       }
                                       cost += ds * opt_.w_obstacle * penalty;
                                       return true;
                                   });
            return ok ? cost : kInfinity;
        }

        /// The state at s on a chain of curves.
        [[nodiscard]] static SlState On(const std::vector<Quintic>& curves, const double s)
        {
            for(const Quintic& q : curves)
                if(s <= q.End())
                    return q.At(s);
            return curves.back().At(curves.back().End());
        }

        /// Moves the car along the solution to `to`, and records its way.
        void Drive(const double to)
        {
            for(const Quintic& q : plan_)
            {
                if(q.End() <= car_.s)
                    continue;
                const double  end = std::min(to, q.End());
                const SlState x   = q.At(end);
                const Quintic part(car_, x);  // the same polynomial, from the car on
                const auto    a = MakeNode(car_, false), b = MakeNode(x, false);
                stats_.driven_cost += OpenCost(part, *a, *b) + ObstacleCost(part, *a, *b);
                const int n = std::max(1, static_cast<int>(std::ceil((end - car_.s) / opt_.output_step)));
                for(int k = 1; k <= n; ++k)
                    driven_.push_back(road_.line.ToCartesian(q.At(k == n ? end : car_.s + (end - car_.s) * k / n)));
                car_ = x;
                if(end >= to)
                    return;
            }
        }

        // ---- the viewer ----------------------------------------------------

        [[nodiscard]] std::vector<Point2> Points(const Quintic& q, const double from, const double to) const
        {
            const int           n = std::max(1, static_cast<int>(std::ceil(to - from)));
            std::vector<Point2> pts;
            for(int k = 0; k <= n; ++k)
                pts.push_back(XY(ToCfg(q.At(k == n ? to : from + (to - from) * k / n))));
            return pts;
        }

        /// The car's footprint where this cycle plans from, and the goal line.
        void ShowCar() const
        {
            const Cfg           c  = ToCfg(car_);
            const double        cs = std::cos(c[2]), sn = std::sin(c[2]);
            std::vector<Point2> box;
            for(const auto& [x, y] : {std::pair{1, 1}, {-1, 1}, {-1, -1}, {1, -1}, {1, 1}})
                box.push_back({c[0] + cs * x * opt_.half_length - sn * y * opt_.half_width,
                               c[1] + sn * x * opt_.half_length + cs * y * opt_.half_width});
            debug::Path("car", box);
            if(!final_)
                debug::Line("goal line", XY(ToCfg({.s = goal_line_, .l = road_.right})),
                            XY(ToCfg({.s = goal_line_, .l = road_.left})));
        }

        PlanStatus Report(const PlanStatus status) const
        {
            LOG(INFO) << "hsl_rrt_star: " << (arrived_ ? "at the goal" : "not at the goal") << " after " << stats_.cycles
                      << " cycles (" << stats_.stalls << " without a solution), at s = " << car_.s << "; history: "
                      << stats_.history_kept << " nodes kept, " << stats_.history_rejected << " rejected";
            return status;
        }

        Road                              road_;
        HslSensing                        sensing_;
        HslRrtStarOptions                 opt_;
        std::vector<ReferenceLine::Point> grid_;  // the line at the multiples of check_step
        HslStats                          stats_;

        // The car, the last solution and the path driven.
        SlState                car_;
        std::vector<SlState>   history_;
        std::vector<Quintic>   plan_;
        std::vector<PathPoint> driven_;
        bool                   arrived_ = false;

        // The cycle.
        Tree              tree_;
        TreeChildren      children_;
        std::vector<Node> nodes_;
        std::vector<int>  goals_;
        bool              has_goal_node_ = false;
        int               best_          = kNone;
        double            shown_cost_    = kInfinity;
        bool              final_         = false;
        double            range_end_     = 0;
        double            goal_line_     = 0;
    };
}
