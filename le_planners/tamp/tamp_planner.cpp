#include "le_planners/tamp/tamp_planner.hpp"
#include "le_planners/algo/debug_draw.hpp"

#include "le_planners/core/config.hpp"
#include "le_planners/tamp/decomposition.hpp"
#include "le_planners/tamp/pddl.hpp"
#include "le_planners/tamp/tamp_robot.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <numbers>
#include <sstream>

namespace le_planners::tamp
{
    namespace
    {
        // Planner parameters
        constexpr int    kMinSteps            = 40;
        constexpr int    kMaxSteps            = 80;
        constexpr int    kMinItersAction      = 100;
        constexpr int    kMaxItersAction      = 200;
        constexpr double kProbSteer           = 0.90;
        constexpr double kDepotReleaseFrac    = 0.5;
        constexpr int    kCostPenalty         = 2;
        constexpr double kRegionGroupPenalty  = 1.75;
        constexpr double kGroupPenalty        = 1.10;
        constexpr double kHCostMin            = 0.000000001;
        constexpr double kHCostMax            = algo::kInfinity;

        Point2 SampleBox(const Box& b, algo::Rng& rng)
        {
            const double x = algo::UniformReal(rng, b[0], b[2]);
            const double y = algo::UniformReal(rng, b[1], b[3]);
            return {x, y};
        }

        /// An action in words, for the viewer.
        std::string Describe(const Action& a)
        {
            const auto n = [](const int i) { return std::to_string(i); };
            switch(a.type)
            {
            case ActionType::kMove:
                return "move from room " + n(a.from_room) + " to room " + n(a.to_room) + " through door " + n(a.door);
            case ActionType::kMoveWithObject:
                return "carry object " + n(a.object) + " from room " + n(a.from_room) + " to room " + n(a.to_room) +
                       " through door " + n(a.door);
            case ActionType::kPickup:
                return "pick up object " + n(a.object) + " in room " + n(a.from_room);
            case ActionType::kRelease:
                return "put down object " + n(a.object) + " in room " + n(a.from_room);
            }
            return "?";
        }

        /// The actions of a plan, numbered, one per line.
        std::string Describe(const ActionPlan& plan)
        {
            std::string out;
            for(std::size_t i = 0; i < plan.actions.size(); ++i)
                out += (i > 0 ? "\n" : "") + std::to_string(i + 1) + ". " + Describe(plan.actions[i]);
            return out;
        }

        /// What one iteration did for its action: the viewer's details.
        void ShowExpansion(const Action& a, const std::vector<Point2>& targets, const bool done)
        {
            algo::debug::Points("target", targets);
            algo::debug::Note("Grew the tree towards " + std::to_string(targets.size()) + " targets for the action \"" +
                              Describe(a) + "\": " + (done ? "done." : "not done yet."));
            algo::debug::Value("targets", targets.size());
            algo::debug::Value("action done", done ? "yes" : "no");
        }
    }

    TampMode ParseMode(const std::string& s)
    {
        if(s.empty() || s == "new")
            return TampMode::kNew;
        if(s == "smap")
            return TampMode::kSmap;
        if(s == "one")
            return TampMode::kOne;
        throw ConfigError("unknown tamp mode '" + s + "' (new | smap | one)");
    }

    // ======================================================================
    // Planner internals
    // ======================================================================
    struct TampPlanner::Impl
    {
        // ---- region groups / groups ---------------------------------------
        struct RegionGroupKey
        {
            int  room;
            int  object;
            bool operator==(const RegionGroupKey&) const = default;
        };
        struct RegionGroupKeyHash
        {
            std::size_t operator()(const RegionGroupKey& k) const noexcept
            {
                return std::hash<int>{}(k.room) * 31u ^ std::hash<int>{}(k.object);
            }
        };
        struct RegionGroup
        {
            int                                                         region = algo::kNone;
            std::vector<int>                                            vids;
            std::unordered_map<RegionGroupKey, double, RegionGroupKeyHash> cache;
            std::optional<RegionGroupKey>                               current;
            [[nodiscard]] double Cost() const { return current ? cache.at(*current) : kHCostMax; }
        };
        struct Group
        {
            std::vector<int>          ds;
            std::vector<RegionGroup>  avail;
            std::vector<int>          region_to_rg;
            ActionPlan                plan;
            std::vector<int>          vids;
            int                       nsel = 0;
            // SMAP
            std::vector<Action> smap_actions;
            std::vector<int>    smap_nplan;
            std::vector<int>    smap_nsel;
            Action              smap_action;
            double              smap_util = -algo::kInfinity;
            // ONE
            int one_index = -1;

            [[nodiscard]] double Cost() const
            {
                if(plan.actions.empty())
                    return kHCostMax;
                return std::pow(plan.cost, 4) * std::pow(kGroupPenalty, nsel);
            }
            [[nodiscard]] double SmapUtil(const std::size_t i) const
            {
                return 1.0 / (smap_nplan[i] * smap_nplan[i] * smap_nsel[i]);
            }
        };
        struct Vertex
        {
            std::vector<double> cs;
            int                 parent   = algo::kNone;
            int                 region   = algo::kNone;
            int                 room     = algo::kNone;
            int                 attached = algo::kNone;
            Point2              proj{};
        };

        Impl(const Problem& p, std::unique_ptr<ClassicalPlanner> c, TampOptions o, algo::Metrics& m, TampPlanner& owner)
            : problem(p), classical(std::move(c)), opt(std::move(o)), metrics(m), self(owner), scene(p.MakeScene())
        {
        }

        const Problem&                    problem;
        std::unique_ptr<ClassicalPlanner> classical;
        TampOptions                       opt;
        algo::Metrics&                    metrics;
        TampPlanner&                      self;
        Scene                             scene;
        TampRobot                         robot;
        Decomposition                     decomposition;
        PddlEncoder                       pddl{problem};
        std::vector<Vertex>               vertices;
        std::vector<std::unique_ptr<Group>> groups;
        ActionCosts                       costs;
        ActionPlan                        action_plan;
        int                               index_in_plan = 0;

        [[nodiscard]] int NumObjects() const { return static_cast<int>(problem.objects.size()); }
        [[nodiscard]] int DsDim() const { return 2 + NumObjects(); }

        // -------------------------------------------------------------------
        // Setup
        // -------------------------------------------------------------------
        void Setup()
        {
            decomposition = Decomposition::Build(problem);
            costs         = PddlEncoder::InitialCosts(problem);
            AddRoot();
        }

        /// Ask the classical planner for a plan from `ds`.
        ActionPlan ComputePlan(const std::vector<int>& ds)
        {
            algo::ScopedTimer t(&metrics, "AITime");
            metrics.Add("AICalls", 1);
            const auto res = classical->Plan(opt.domain_pddl, pddl.Encode(ds, costs));
            if(!res)
                return {};
            auto plan = PddlEncoder::Decode(*res);
            metrics.Add("AILength", static_cast<double>(plan.actions.size()));
            return plan;
        }

        void RecomputeCost(ActionPlan& plan) const
        {
            plan.cost = 0;
            for(const auto& a : plan.actions)
                plan.cost += costs.at(a);
        }

        // -------------------------------------------------------------------
        // Continuous / discrete state
        // -------------------------------------------------------------------
        [[nodiscard]] Cfg ObjectState(const std::vector<double>& cs, const int i) const
        {
            const std::size_t k = TampRobot::kDim + 3 * static_cast<std::size_t>(i);
            return {cs[k], cs[k + 1], cs[k + 2]};
        }
        void SetObjectState(std::vector<double>& cs, const int i, const Cfg& c) const
        {
            const std::size_t k = TampRobot::kDim + 3 * static_cast<std::size_t>(i);
            cs[k]               = c[0];
            cs[k + 1]           = c[1];
            cs[k + 2]           = c[2];
        }
        [[nodiscard]] static Cfg RobotCfg(const std::vector<double>& cs) { return {cs[0], cs[1], cs[2]}; }
        [[nodiscard]] Point2 ObjectPoint(const std::vector<double>& cs, const int i) const
        {
            return Apply(ObjectState(cs, i), problem.objects[static_cast<std::size_t>(i)].shape.SomePointInside());
        }
        [[nodiscard]] Cfg ObjectWhenAttached(const std::vector<double>& cs, const int i) const
        {
            return Compose(RobotCfg(cs), ObjectState(cs, i));
        }
        void UpdateObjectWhenPickedUp(std::vector<double>& cs, const int i) const
        {
            const Point2 p = robot.PickupPoint(cs);
            const Cfg    c{p[0], p[1], ObjectState(cs, i)[2]};
            SetObjectState(cs, i, Compose(Inverse(RobotCfg(cs)), c));
        }
        void UpdateObjectWhenReleased(std::vector<double>& cs, const int i) const
        {
            SetObjectState(cs, i, ObjectWhenAttached(cs, i));
        }

        [[nodiscard]] std::vector<int> DiscreteState(const std::vector<double>& cs, const int attached) const
        {
            std::vector<int> ds(static_cast<std::size_t>(DsDim()));
            ds[0] = problem.RoomOf(robot.PickupPoint(cs));
            for(int i = 0; i < NumObjects(); ++i)
                ds[static_cast<std::size_t>(2 + i)] = i == attached ? ds[0] : problem.RoomOf(ObjectPoint(cs, i));
            ds[1] = attached;
            return ds;
        }

        [[nodiscard]] bool DiscreteSolved(const std::vector<int>& ds) const
        {
            if(ds[1] >= 0)
                return false;
            for(int i = 0; i < NumObjects(); ++i)
                if(problem.objects[static_cast<std::size_t>(i)].goal_room != ds[static_cast<std::size_t>(2 + i)])
                    return false;
            return true;
        }

        // -------------------------------------------------------------------
        // Collision and action completion
        // -------------------------------------------------------------------
        [[nodiscard]] bool Collision(const std::vector<double>& cs, const Action& a) const
        {
            algo::ScopedTimer t(&metrics, "CollisionTime");
            const Cfg rc = RobotCfg(cs);
            if(scene.Collides(robot.BoxWithAttachment().Transformed(rc)))
                return true;
            const bool carrying = a.type == ActionType::kMoveWithObject || a.type == ActionType::kRelease;
            const auto body     = robot.BoxNoAttachment().Transformed(rc);
            for(int i = 0; i < NumObjects(); ++i)
            {
                if(i == a.object && carrying)
                    continue;
                if(geometry::PolygonsIntersect(problem.objects[static_cast<std::size_t>(i)].shape.Transformed(ObjectState(cs, i)), body))
                    return true;
            }
            if(carrying && scene.Collides(problem.objects[static_cast<std::size_t>(a.object)].shape.Transformed(
                               ObjectWhenAttached(cs, a.object))))
                return true;
            return false;
        }

        bool ActionComplete(std::vector<double>& cs, const Action& a) const
        {
            const Point2 p = robot.PickupPoint(cs);
            switch(a.type)
            {
            case ActionType::kPickup:
                if(robot.CanBePickedUp(cs, ObjectPoint(cs, a.object)))
                {
                    UpdateObjectWhenPickedUp(cs, a.object);
                    return true;
                }
                return false;
            case ActionType::kMove:
            case ActionType::kMoveWithObject:
                return problem.RoomOf(p) == a.to_room;
            case ActionType::kRelease:
            {
                const Box&   d = problem.rooms[static_cast<std::size_t>(a.to_room)].depot;
                const double c = kDepotReleaseFrac;
                if(p[0] >= ((1 + c) * d[0] / 2 + (1 - c) * d[2] / 2) && p[0] <= ((1 - c) * d[0] / 2 + (1 + c) * d[2] / 2) &&
                   p[1] >= ((1 + c) * d[1] / 2 + (1 - c) * d[3] / 2) && p[1] <= ((1 - c) * d[1] / 2 + (1 + c) * d[3] / 2))
                {
                    UpdateObjectWhenReleased(cs, a.object);
                    return true;
                }
                return false;
            }
            }
            return false;
        }

        // -------------------------------------------------------------------
        // Region groups (decomposition A* costs)
        // -------------------------------------------------------------------
        void ReadyForNewAction(RegionGroup& rg, const Action* a) const
        {
            if(!a)
            {
                rg.current.reset();
                return;
            }
            const RegionGroupKey key{a->to_room, a->object};
            rg.current = key;
            if(!rg.cache.contains(key))
                rg.cache.emplace(key, std::max(decomposition.PathCost(rg.region, *a, problem), kHCostMin));
        }

        // -------------------------------------------------------------------
        // Groups
        // -------------------------------------------------------------------
        Point2 SelectTarget(const Action& a, algo::Rng& rng) const
        {
            const auto& to = problem.rooms[static_cast<std::size_t>(a.to_room)];
            if(a.type == ActionType::kPickup)
            {
                if(algo::UniformReal(rng) < 0.1)
                    return Apply(problem.objects[static_cast<std::size_t>(a.object)].cfg,
                                 problem.objects[static_cast<std::size_t>(a.object)].shape.SomePointInside());
                // Note: the object's polygon point is placed at its initial pose.
                return SampleBox(algo::UniformReal(rng) < 0.5 ? to.depot : to.box, rng);
            }
            if(a.type == ActionType::kRelease)
                return SampleBox(algo::UniformReal(rng) < 0.5 ? to.depot : to.box, rng);
            const auto& from = problem.rooms[static_cast<std::size_t>(a.from_room)];
            return SampleBox(algo::UniformReal(rng) < 0.5 ? from.box : to.box, rng);
        }

        int NearestOf(const std::vector<int>& vids, const Point2& target) const
        {
            int    best  = vids.empty() ? algo::kNone : vids.back();
            double dbest = algo::kInfinity;
            for(auto it = vids.rbegin(); it != vids.rend(); ++it)
            {
                const double d = algo::PointDistanceSquared(target, vertices[static_cast<std::size_t>(*it)].proj);
                if(d < dbest)
                {
                    dbest = d;
                    best  = *it;
                }
            }
            return best;
        }

        RegionGroup& SelectRegionGroup(Group& g) const
        {
            double cmin = algo::kInfinity;
            int    imin = 0;
            for(int i = static_cast<int>(g.avail.size()) - 1; i >= 0; --i)
                if(const double c = g.avail[static_cast<std::size_t>(i)].Cost(); c < cmin)
                {
                    cmin = c;
                    imin = i;
                }
            auto& rg = g.avail[static_cast<std::size_t>(imin)];
            if(rg.current)
                rg.cache[*rg.current] *= kRegionGroupPenalty;
            return rg;
        }

        int SelectTargetAndVertex(Group& g, const Action& a, Point2& target, algo::Rng& rng) const
        {
            if(algo::UniformReal(rng) < 0.2)
            {
                const long last  = static_cast<long>(g.vids.size()) - 1;
                const long first = std::max<long>(0, last - 50);
                return g.vids[static_cast<std::size_t>(algo::UniformInt(rng, first, last))];
            }
            target = SelectTarget(a, rng);
            return NearestOf(SelectRegionGroup(g).vids, target);
        }

        void GroupAddVertex(Group& g, const int vid, const Action* first)
        {
            const auto& v = vertices[static_cast<std::size_t>(vid)];
            if(g.region_to_rg.empty())
                g.region_to_rg.assign(decomposition.NumRegions(), algo::kNone);
            int& idx = g.region_to_rg[static_cast<std::size_t>(v.region)];
            if(idx < 0)
            {
                idx = static_cast<int>(g.avail.size());
                RegionGroup rg;
                rg.region = v.region;
                g.avail.push_back(std::move(rg));
                g.avail.back().vids.push_back(vid);
                ReadyForNewAction(g.avail.back(), first);
            }
            else
                g.avail[static_cast<std::size_t>(idx)].vids.push_back(vid);
            g.vids.push_back(vid);
        }

        void SmapActionSelect(Group& g, algo::Rng& rng) const
        {
            double tw = 0;
            for(std::size_t i = 0; i < g.smap_actions.size(); ++i)
                tw += g.SmapUtil(i);
            const double r = algo::UniformReal(rng, 0, tw);
            double       w = 0;
            int          i = static_cast<int>(g.smap_actions.size()) - 1;
            for(; i >= 0; --i)
            {
                w += g.SmapUtil(static_cast<std::size_t>(i));
                if(w >= r)
                    break;
            }
            i = std::max(i, 0);  // rounding could leave i == -1
            g.smap_action = g.smap_actions[static_cast<std::size_t>(i)];
            g.smap_util   = g.SmapUtil(static_cast<std::size_t>(i));
            ++g.smap_nsel[static_cast<std::size_t>(i)];
        }

        void SmapNewActionPlan(Group& g, algo::Rng& rng)
        {
            double umax = -algo::kInfinity;
            for(std::size_t i = 0; i < g.smap_actions.size(); ++i)
                umax = std::max(umax, g.SmapUtil(i));
            if(umax >= 0.001)
                return;
            const auto plan = ComputePlan(g.ds);
            if(plan.actions.empty())
                return;
            if(std::find(g.smap_actions.begin(), g.smap_actions.end(), plan.actions[0]) != g.smap_actions.end())
                return;
            g.smap_actions.push_back(plan.actions[0]);
            g.smap_nplan.push_back(static_cast<int>(plan.actions.size()));
            g.smap_nsel.push_back(1);
            SmapActionSelect(g, rng);
        }

        /// Adds a vertex to its group.
        void GroupsAddVertex(const int vid, const ActionPlan* ap, const bool adone, algo::Rng& rng)
        {
            const auto& v  = vertices[static_cast<std::size_t>(vid)];
            const auto  ds = DiscreteState(v.cs, v.attached);
            Group*      g  = nullptr;
            for(auto& other : groups)
                if(other->ds == ds)
                {
                    g = other.get();
                    break;
                }
            if(!g)
            {
                groups.push_back(std::make_unique<Group>());
                g     = groups.back().get();
                g->ds = ds;
                if(DiscreteSolved(ds))
                    self.vid_at_goal_ = vid;
                if(opt.mode == TampMode::kSmap)
                    SmapNewActionPlan(*g, rng);
                else if(opt.mode == TampMode::kOne)
                    g->one_index = index_in_plan + (adone ? 1 : 0);
            }
            GroupAddVertex(*g, vid, ap && !ap->actions.empty() ? &ap->actions[0] : nullptr);
            if(ap && g->plan.actions.empty() && opt.mode == TampMode::kNew)
            {

                if(adone && !ap->actions.empty())
                {
                    g->plan.actions.assign(ap->actions.begin() + 1, ap->actions.end());
                    g->plan.cost = ap->cost - costs.at(ap->actions[0]);
                }
                else
                    g->plan = *ap;
            }
        }

        // -------------------------------------------------------------------
        // Tree
        // -------------------------------------------------------------------
        void AddRoot()
        {
            std::vector<double> cs(TampRobot::kDim + 3 * problem.objects.size(), 0.0);
            cs[0] = problem.robot_init[0];
            cs[1] = problem.robot_init[1];
            cs[2] = problem.robot_init[2];
            for(int i = 0; i < NumObjects(); ++i)
                SetObjectState(cs, i, problem.objects[static_cast<std::size_t>(i)].cfg);
            algo::Rng rng(0);  // root group creation needs no randomness in NEW/ONE; SMAP plans here
            if(AddVertex(cs, algo::kNone, nullptr, false, rng) < 0)
                throw ConfigError("tamp: the robot's pick-up point starts outside the decomposition");
        }

        int AddVertex(const std::vector<double>& cs, const int parent, const Action* a, const bool adone, algo::Rng& rng)
        {
            algo::ScopedTimer t(&metrics, "AddVertexTime");
            const Point2 p   = robot.PickupPoint(cs);
            const int    rid = decomposition.Locate(p);
            if(rid < 0)
                return algo::kNone;
            const int room = problem.RoomOf(p);
            if(a && room != a->from_room && room != a->to_room)
                return algo::kNone;
            Vertex v;
            v.cs     = cs;
            v.parent = parent;
            v.region = rid;
            v.room   = room;
            v.proj   = p;
            if(a && (a->type == ActionType::kMoveWithObject || (a->type == ActionType::kPickup && adone) ||
                     (a->type == ActionType::kRelease && !adone)))
                v.attached = a->object;
            vertices.push_back(std::move(v));
            const int vid = static_cast<int>(vertices.size()) - 1;
            if(parent >= 0 && self.on_edge)
                self.on_edge(vertices[static_cast<std::size_t>(parent)].proj, vertices[static_cast<std::size_t>(vid)].proj);
            GroupsAddVertex(vid, a ? &action_plan : nullptr, adone, rng);
            return vid;
        }

        bool ExpandFrom(int vid, const Point2& target, const Action& a, algo::Rng& rng)
        {
            algo::ScopedTimer t(&metrics, "ExpandTime");
            const double prob_steer = opt.mode == TampMode::kSmap ? 0.1 : kProbSteer;
            const bool   steer      = algo::UniformReal(rng) < prob_steer;
            const int    nr_steps   = static_cast<int>(algo::UniformInt(rng, kMinSteps, kMaxSteps));
            double       u[2]{0, 0};
            bool         adone = false;
            if(steer)
                robot.StartSteerToPosition(rng);
            else
                robot.SampleControl(u, rng);
            for(int i = 0; i < nr_steps && self.vid_at_goal_ < 0; ++i)
            {
                const auto&         s    = vertices[static_cast<std::size_t>(vid)].cs;
                std::vector<double> snew = s;
                if(steer)
                    robot.SteerToPosition(s, target, u);
                robot.SimulateOneStep(s, u, snew, rng);
                adone = adone || ActionComplete(snew, a);
                if(Collision(snew, a))
                    return false;
                const int vnew = AddVertex(snew, vid, &a, adone, rng);
                if(vnew < 0)
                    return false;
                if(adone)
                    return true;
                vid = vnew;
            }
            return adone;
        }

        // -------------------------------------------------------------------
        // Run modes
        // -------------------------------------------------------------------
        Group* SelectGroup(int* pos)
        {
            double cmin = algo::kInfinity;
            int    imin = 0;
            for(int i = static_cast<int>(groups.size()) - 1; i >= 0; --i)
                if(const double c = groups[static_cast<std::size_t>(i)]->Cost(); c < cmin)
                {
                    cmin = c;
                    imin = i;
                }
            *pos = imin;
            ++groups[static_cast<std::size_t>(imin)]->nsel;
            return groups[static_cast<std::size_t>(imin)].get();
        }

        /// One expansion (mode NEW). Returns false if no group has a plan.
        bool Expand(algo::Rng& rng)
        {
            if(groups.size() == 1 && groups[0]->plan.actions.empty())
                groups[0]->plan = ComputePlan(groups[0]->ds);
            int    pos   = 0;
            Group* group = SelectGroup(&pos);
            if(group->plan.actions.empty())
            {
                LOG(ERROR) << "tamp: no group has an action plan (is fast-downward working?)";
                return false;
            }
            action_plan          = group->plan;
            const Action a       = group->plan.actions[0];
            const bool   show    = algo::debug::Enabled();
            if(show)
            {
                algo::debug::Context("action", Describe(a));
                algo::debug::Context("action plan", Describe(group->plan));
                algo::debug::Value("group", pos);
            }
            for(auto& rg : group->avail)
                ReadyForNewAction(rg, &a);
            const std::size_t nr_start = group->avail.size();
            bool              failed   = false;
            bool              adone    = false;
            std::vector<Point2> targets;
            const int nr_iters = static_cast<int>(algo::UniformInt(rng, kMinItersAction, kMaxItersAction));
            for(int i = 0; i < nr_iters && !adone && self.vid_at_goal_ < 0; ++i)
            {
                Point2    target{};
                const int vid = SelectTargetAndVertex(*group, a, target, rng);
                if(show)
                    targets.push_back(target);
                adone         = ExpandFrom(vid, target, a, rng);
                if(i > 10 && group->avail.size() == nr_start)
                {
                    for(auto& rg : group->avail)
                        if(rg.current)
                            rg.cache[*rg.current] *= std::pow(kRegionGroupPenalty, 10);
                    failed = true;
                    break;
                }
            }
            if(show)
            {
                ShowExpansion(a, targets, adone);
                if(failed)
                    algo::debug::Note("The tree did not reach a new region group: the group is penalised.");
            }
            if(!adone)
            {
                auto& c = costs.at(a);
                if(c < INT_MAX / kCostPenalty)
                {
                    c *= kCostPenalty;
                    for(auto& g : groups)
                        if(!g->plan.actions.empty())
                            RecomputeCost(g->plan);
                }
                group->plan = {};
                if(!failed)
                    group->plan = ComputePlan(group->ds);
            }
            if(failed && groups.size() > 1)
                groups.erase(groups.begin() + pos);
            return true;
        }

        /// One iteration of mode SMAP.
        bool SmapExpand(algo::Rng& rng)
        {
            double tw = 0;
            for(const auto& g : groups)
                if(!g->smap_actions.empty())
                    tw += g->smap_util;
            if(tw <= 0)
                return false;
            const double r = algo::UniformReal(rng, 0, tw);
            double       w = 0;
            Group*       g = nullptr;
            for(int i = static_cast<int>(groups.size()) - 1; i >= 0 && !g; --i)
                if(!groups[static_cast<std::size_t>(i)]->smap_actions.empty())
                {
                    w += groups[static_cast<std::size_t>(i)]->smap_util;
                    if(w >= r)
                        g = groups[static_cast<std::size_t>(i)].get();
                }
            if(!g)
                for(auto& other : groups)
                    if(!other->smap_actions.empty())
                        g = other.get();
            SmapNewActionPlan(*g, rng);
            SmapActionSelect(*g, rng);
            const Action a = g->smap_action;
            for(auto& rg : g->avail)
                ReadyForNewAction(rg, &a);
            action_plan.actions = {a};
            const bool show     = algo::debug::Enabled();
            if(show)
                algo::debug::Context("action", Describe(a));
            const int nr_iters  = static_cast<int>(algo::UniformInt(rng, kMinItersAction, kMaxItersAction));
            bool      adone     = false;
            std::vector<Point2> targets;
            for(int i = 0; i < nr_iters && !adone && self.vid_at_goal_ < 0; ++i)
            {
                const Point2 target = SelectTarget(a, rng);
                const int    vid    = NearestOf(g->vids, target);
                if(show)
                    targets.push_back(target);
                adone               = ExpandFrom(vid, target, a, rng);
            }
            if(show)
                ShowExpansion(a, targets, adone);
            if(auto& c = costs.at(a); c < INT_MAX / kCostPenalty)
                c *= kCostPenalty;
            return true;
        }

        /// One iteration of mode ONE.
        bool OneExpand(algo::Rng& rng)
        {
            if(action_plan.actions.empty())
            {
                action_plan = ComputePlan(groups[0]->ds);
                if(action_plan.actions.empty())
                    return false;
            }
            Group* g = groups[static_cast<std::size_t>(algo::UniformInt(rng, 0, static_cast<long>(groups.size()) - 1))].get();
            if(g->one_index < 0)
                g->one_index = 0;
            if(g->one_index >= static_cast<int>(action_plan.actions.size()))
                return true;  // this group is past the end of the plan
            index_in_plan  = g->one_index;
            const Action a = action_plan.actions[static_cast<std::size_t>(g->one_index)];
            const bool   show = algo::debug::Enabled();
            if(show)
            {
                algo::debug::Context("action", Describe(a));
                algo::debug::Context("action plan", Describe(action_plan));
            }
            bool         adone = false;
            std::vector<Point2> targets;
            for(int i = 0; i < 200 && !adone && self.vid_at_goal_ < 0; ++i)
            {
                const Point2 target = SelectTarget(a, rng);
                if(show)
                    targets.push_back(target);
                adone               = ExpandFrom(NearestOf(g->vids, target), target, a, rng);
            }
            if(show)
                ShowExpansion(a, targets, adone);
            return true;
        }
    };

    // ======================================================================
    TampPlanner::TampPlanner(Problem problem, std::unique_ptr<ClassicalPlanner> classical, TampOptions opt)
        : problem_(std::move(problem))
    {
        impl_ = std::make_unique<Impl>(problem_, std::move(classical), std::move(opt), metrics_, *this);
        algo::ScopedTimer t(&metrics_, "TimePreprocess");
        impl_->Setup();
    }

    TampPlanner::~TampPlanner() = default;

    algo::PlanStatus TampPlanner::Run(const algo::Termination& term, algo::Rng& rng)
    {
        if(impl_->opt.mode == TampMode::kSmap && impl_->groups.size() == 1 && impl_->groups[0]->smap_actions.empty())
            impl_->SmapNewActionPlan(*impl_->groups[0], rng);
        algo::debug::Layers({"target"});
        algo::TerminationClock clock(term);
        while(!Solved() && !clock.Tick())
        {
            bool ok = true;
            switch(impl_->opt.mode)
            {
            case TampMode::kNew:
                ok = impl_->Expand(rng);
                break;
            case TampMode::kSmap:
                ok = impl_->SmapExpand(rng);
                break;
            case TampMode::kOne:
                ok = impl_->OneExpand(rng);
                break;
            }
            if(!ok)
                return algo::PlanStatus::kFailed;
        }
        metrics_.Set("Vertices", static_cast<double>(impl_->vertices.size()));
        metrics_.Set("Groups", static_cast<double>(impl_->groups.size()));
        return Solved() ? algo::PlanStatus::kSolved : algo::PlanStatus::kNotSolved;
    }

    std::vector<TampPlanner::Step> TampPlanner::Solution() const
    {
        std::vector<Step> out;
        for(int v = vid_at_goal_; v >= 0; v = impl_->vertices[static_cast<std::size_t>(v)].parent)
            out.push_back({impl_->vertices[static_cast<std::size_t>(v)].cs, impl_->vertices[static_cast<std::size_t>(v)].attached});
        std::reverse(out.begin(), out.end());
        return out;
    }

    Cfg TampPlanner::ObjectPose(const std::vector<double>& cs, const int i, const int attached) const
    {
        return i == attached ? impl_->ObjectWhenAttached(cs, i) : impl_->ObjectState(cs, i);
    }
}
