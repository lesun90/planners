#pragma once
// Unlabelled multi-robot planner (experimental). Any robot may occupy any goal. Vertices remember which goal
// regions are still uncovered; goals are assigned to robots with the
// Hungarian algorithm; "action groups" (regions + remaining goals) and
// region groups are selected by penalised weights, and cooperative discrete
// paths guide target generation as in the cooperative planner.
// Standard library only.

#include "le_planners/algo/hungarian.hpp"
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/team.hpp"

#include <algorithm>
#include <map>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct UnlabeledOptions
    {
        int    min_steps           = 20;
        int    max_steps           = 100;
        double prob_select_nearest = 0.9;
        double select_penalty      = 0.8;
        double robot_min_dist      = 4.0;
        int    groups_per_action   = 10;  // group selections per action group
    };

    template <Vehicle V>
    class UnlabeledPlanner
    {
    public:
        TeamObserver observer;
        Metrics*     metrics = nullptr;

        UnlabeledPlanner(std::vector<RobotAgent<V>>& agents, const Roadmap& roadmap, MultiAgentSearchFn search,
                         UnlabeledOptions opt = {})
            : agents_(agents), roadmap_(roadmap), search_(std::move(search)), opt_(opt)
        {
            order_.resize(agents_.size());
            std::iota(order_.begin(), order_.end(), 0);
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0)
            {
                for(auto& a : agents_)
                    if(!a.GetVehicle().IsStateValid())
                        return PlanStatus::kInvalidStart;
                AddVertex(kNone, roadmap_.GoalRegions(), rng);
            }
            // One iteration is one extension; an action group is kept for
            // groups_per_action of them.
            TerminationClock clock(term);
            ActionGroup*     ag   = nullptr;
            int              left = 0;
            while(!Solved() && !clock.Tick())
            {
                if(left == 0)
                {
                    ag = SelectMax(actions_);
                    if(!ag)
                        return PlanStatus::kFailed;
                    Penalize(*ag, actions_);
                    left = opt_.groups_per_action;
                }
                --left;
                Group* g = SelectMax(ag->groups);
                if(!g)
                {
                    left = 0;
                    continue;
                }
                Penalize(*g, ag->groups);
                const int vid = SelectTargetAndVertex(*g, rng);
                Extend(*ag, vid, rng);
            }
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        [[nodiscard]] bool            Solved() const { return solved_ != kNone; }
        [[nodiscard]] const TeamTree& GetTree() const { return tree_; }
        [[nodiscard]] TeamSolution    Solution() const { return Solved() ? tree_.Extract(solved_) : TeamSolution{}; }

    private:
        struct Group
        {
            double           weight = 0;
            std::vector<int> targets;
            std::vector<int> vids;
            MultiAgentPaths  paths;
        };
        struct ActionGroup
        {
            double                            weight = 0;
            std::vector<int>                  targets;
            std::map<std::vector<int>, Group> groups;
        };

        template <typename T>
        static T* SelectMax(std::map<std::vector<int>, T>& m)
        {
            T*     best  = nullptr;
            double wbest = -kInfinity;
            for(auto& [k, x] : m)
                if(x.weight > wbest)
                {
                    wbest = x.weight;
                    best  = &x;
                }
            return best;
        }
        template <typename T>
        void Penalize(T& x, std::map<std::vector<int>, T>& m) const
        {
            x.weight *= opt_.select_penalty;
            if(x.weight < kEpsilon)
                for(auto& [k, other] : m)
                    other.weight /= opt_.select_penalty;
        }

        std::optional<MultiAgentPaths> Search(const std::vector<int>& inits, const std::vector<int>& goals, Rng& rng)
        {
            ScopedTimer t(metrics, "FindPathTime");
            if(metrics)
                metrics->Add("NrFindPath", 1);
            MultiAgentQuery q{inits, goals};
            auto            paths = search_(q, rng);
            if(!IsSolved(paths, q))
                return std::nullopt;
            return paths;
        }

        /// Two rounds of Hungarian assignment of remaining
        /// goal regions to robots. Returns the target region per robot and the
        /// squared cost of the second round in `rcost`.
        std::vector<int> FindGoals(std::vector<int> inits, std::vector<int> goals, double& rcost) const
        {
            ScopedTimer t(metrics, "SetGoals");
            auto cost_matrix = [&](const std::vector<int>& from, const std::vector<int>& to)
            {
                std::vector<std::vector<double>> m(from.size());
                for(std::size_t r = 0; r < from.size(); ++r)
                    for(const int g : to)
                        m[r].push_back(roadmap_.DistToGoal(from[r], roadmap_.GoalIndexOfRegion(g)));
                return m;
            };
            const auto first = SolveAssignment(cost_matrix(inits, goals));
            std::vector<int> result(inits.size());
            for(std::size_t i = 0; i < inits.size(); ++i)
                result[i] = first.assignment[i] < 0 ? inits[i] : goals[static_cast<std::size_t>(first.assignment[i])];
            for(std::size_t i = 0; i < result.size(); ++i)
            {
                inits[i] = result[i];
                std::erase(goals, result[i]);
            }
            const auto second = SolveAssignment(cost_matrix(inits, goals));
            rcost             = 0;
            for(std::size_t i = 0; i < second.assignment.size(); ++i)
            {
                if(second.assignment[i] < 0)
                    continue;
                const double d = roadmap_.DistToGoal(
                    inits[i], roadmap_.GoalIndexOfRegion(goals[static_cast<std::size_t>(second.assignment[i])]));
                rcost += d * d;
            }
            return result;
        }

        void AddToGroup(ActionGroup& ag, const int vid, Rng& rng)
        {
            const auto& key = tree_[vid].regions;
            auto        it  = ag.groups.find(key);
            if(it == ag.groups.end())
            {
                auto paths = Search(key, ag.targets, rng);
                if(!paths)
                    return;
                Group g;
                g.targets = ag.targets;
                g.weight  = 1000.0 / PathsCost(roadmap_, *paths, {key, ag.targets});
                g.paths   = std::move(*paths);
                it        = ag.groups.emplace(key, std::move(g)).first;
            }
            auto& vids = it->second.vids;
            if(std::find(vids.begin(), vids.end(), vid) == vids.end())  // no duplicates
                vids.push_back(vid);
        }

        ActionGroup* AddToActionGroup(const int vid, Rng& rng)
        {
            const auto&      regions = tree_[vid].regions;
            const auto&      remain  = remain_[static_cast<std::size_t>(vid)];
            std::vector<int> key     = regions;
            key.insert(key.end(), remain.begin(), remain.end());
            auto it = actions_.find(key);
            if(it == actions_.end())
            {
                ActionGroup ag;
                double      rcost = 0;
                ag.targets        = FindGoals(regions, remain, rcost);
                auto paths        = Search(regions, ag.targets, rng);
                if(!paths)
                    return nullptr;
                ag.weight = 1000.0 / (rcost + PathsCost(roadmap_, *paths, {regions, ag.targets}));
                it        = actions_.emplace(key, std::move(ag)).first;
            }
            AddToGroup(it->second, vid, rng);
            return &it->second;
        }

        int AddVertex(const int parent, const std::vector<int>& parent_remain, Rng& rng)
        {
            tree_.vertices.push_back(SnapshotTeam<V>(agents_, parent));
            const int vid    = tree_.Size() - 1;
            auto      remain = parent_remain;
            for(const int r : tree_[vid].regions)
                std::erase(remain, r);
            remain_.push_back(remain);
            AddToActionGroup(vid, rng);
            if(remain.empty())
                solved_ = vid;
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        int SelectTargetAndVertex(Group& g, Rng& rng)
        {
            if(UniformReal(rng) < 1 - opt_.prob_select_nearest)
                return g.vids[static_cast<std::size_t>(UniformInt(rng, 0, static_cast<long>(g.vids.size()) - 1))];
            for(std::size_t r = 0; r < agents_.size(); ++r)
            {
                agents_[r].SetPath(g.paths[r]);
                agents_[r].GenerateTarget(rng);
            }
            int    best  = g.vids.front();
            double dbest = kInfinity;
            for(const int v : g.vids)
            {
                double s = 0;
                for(std::size_t r = 0; r < agents_.size(); ++r)
                    s += PointDistanceSquared(agents_[r].Target(), XY(tree_[v].cfgs[r]));
                if(s < dbest)
                {
                    dbest = s;
                    best  = v;
                }
            }
            return best;
        }

        void Extend(ActionGroup& ag, const int vid, Rng& rng)
        {
            const int nr_steps = static_cast<int>(UniformInt(rng, opt_.min_steps, opt_.max_steps));
            for(std::size_t r = 0; r < agents_.size(); ++r)
            {
                agents_[r].GetVehicle().SetState(tree_[vid].states[r]);
                agents_[r].StartSteerToTarget(rng);
            }
            Shuffle(rng, order_);
            int parent = vid;
            for(int i = 0; i < nr_steps && !Solved(); ++i)
            {
                for(const int ri : order_)
                {
                    auto& a = agents_[static_cast<std::size_t>(ri)];
                    a.SteerToTarget(rng);
                    if(a.HasReachTarget())
                    {
                        a.GenerateTarget(rng);
                        a.StartSteerToTarget(rng);
                    }
                }
                bool valid;
                {
                    ScopedTimer t(metrics, "ValidateCheckTime");
                    valid = TeamValid<V>(agents_, opt_.robot_min_dist, true, metrics);
                }
                if(!valid)
                    return;
                const int vnew = AddVertex(parent, remain_[static_cast<std::size_t>(parent)], rng);
                AddToGroup(ag, vnew, rng);
                parent = vnew;
            }
        }

        std::vector<RobotAgent<V>>&             agents_;
        const Roadmap&                          roadmap_;
        MultiAgentSearchFn                      search_;
        UnlabeledOptions                        opt_;
        std::vector<int>                        order_;
        TeamTree                                tree_;
        std::vector<std::vector<int>>           remain_;
        std::map<std::vector<int>, ActionGroup> actions_;
        int                                     solved_ = kNone;
    };
}
