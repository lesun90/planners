#pragma once
// Cooperative multi-robot planner.
//
// Paper: [ICAPS17] Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics,
// ICAPS 2017 (docs/papers/PaperICAPS17.pdf)
// Extended in [JAIR18] Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion
// Planning, JAIR 63, 2018 (docs/papers/PaperJAIR18.pdf)
//
// A motion
// tree in the composite state space, whose vertices are grouped by the tuple
// of roadmap regions the robots occupy; each group is guided by cooperative
// discrete paths (any MultiAgentSearchFn). Standard library only.

#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/roadmap.hpp"
#include "le_planners/algo/team.hpp"

#include <map>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct CooperativeOptions
    {
        int    min_steps           = 20;
        int    max_steps           = 100;
        double prob_select_nearest = 0.9;  // PLANNER_PROBABILITY_SELECT_NEAREST_VERTEX
        double select_penalty      = 0.8;  // PLANNER_SELECTION_PENALTY
        double robot_min_dist      = 4.0;  // ROBOT_LENGTH
    };

    template <Vehicle V>
    class CooperativePlanner
    {
    public:
        struct Group
        {
            std::vector<int> vids;
            double           weight = 0;
            MultiAgentPaths  paths;
        };
        TeamObserver observer;
        Metrics*     metrics = nullptr;

        CooperativePlanner(std::vector<RobotAgent<V>>& agents, const Roadmap& roadmap, MultiAgentSearchFn search,
                           CooperativeOptions opt = {})
            : agents_(agents), roadmap_(roadmap), search_(std::move(search)), opt_(opt)
        {
            for(auto& a : agents_)
                goal_regions_.push_back(roadmap_.Locate(a.Goal().Center()));
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0)
            {
                for(auto& a : agents_)
                    if(!a.GetVehicle().IsStateValid())
                        return PlanStatus::kInvalidStart;
                AddVertex(kNone, rng);
            }
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
            {
                Group* g = SelectGroup();
                if(!g)
                    return PlanStatus::kFailed;
                const int vid = SelectTargetAndVertex(*g, rng);
                Extend(vid, rng);
                g->weight *= opt_.select_penalty;
                if(g->weight < kEpsilon)
                {
                    for(auto& [k, other] : groups_)
                        other.weight /= opt_.select_penalty;
                    if(auto paths = Search(KeyOf(*g), rng))
                    {
                        g->paths  = std::move(*paths);
                        g->weight = 1000 / PathsCost(roadmap_, g->paths, Query(KeyOf(*g)));
                    }
                }
            }
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        [[nodiscard]] bool            Solved() const { return solved_ != kNone; }
        [[nodiscard]] const TeamTree& GetTree() const { return tree_; }
        [[nodiscard]] TeamSolution    Solution() const { return Solved() ? tree_.Extract(solved_) : TeamSolution{}; }
        [[nodiscard]] std::size_t     NumGroups() const { return groups_.size(); }

    private:
        [[nodiscard]] MultiAgentQuery Query(const std::vector<int>& inits) const { return {inits, goal_regions_}; }

        std::optional<MultiAgentPaths> Search(const std::vector<int>& inits, Rng& rng)
        {
            ScopedTimer t(metrics, "FindPathTime");
            if(metrics)
                metrics->Add("NrFindPath", 1);
            auto q     = Query(inits);
            auto paths = search_(q, rng);
            if(!IsSolved(paths, q))
                return std::nullopt;
            return paths;
        }

        const std::vector<int>& KeyOf(const Group& g) const
        {
            for(const auto& [k, other] : groups_)
                if(&other == &g)
                    return k;
            static const std::vector<int> kEmpty;
            return kEmpty;
        }

        Group* SelectGroup()
        {
            Group* best  = nullptr;
            double wbest = -kInfinity;
            for(auto& [k, g] : groups_)
                if(g.weight > wbest)
                {
                    wbest = g.weight;
                    best  = &g;
                }
            return best;
        }

        int SelectTargetAndVertex(Group& g, Rng& rng)
        {
            for(std::size_t r = 0; r < agents_.size(); ++r)
            {
                agents_[r].SetPath(g.paths[r]);
                agents_[r].GenerateTarget(rng);
            }
            if(UniformReal(rng) < 1 - opt_.prob_select_nearest)
                return g.vids[static_cast<std::size_t>(UniformInt(rng, 0, static_cast<long>(g.vids.size()) - 1))];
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

        void Extend(const int vid, Rng& rng)
        {
            const int nr_steps = static_cast<int>(UniformInt(rng, opt_.min_steps, opt_.max_steps));
            for(std::size_t r = 0; r < agents_.size(); ++r)
            {
                agents_[r].GetVehicle().SetState(tree_[vid].states[r]);
                agents_[r].StartSteerToTarget(rng);
            }
            std::vector<int> order(agents_.size());
            std::iota(order.begin(), order.end(), 0);
            Permute(rng, order);

            int parent = vid;
            for(int i = 0; i < nr_steps && !Solved(); ++i)
            {
                for(const int r : order)
                {
                    auto& a = agents_[static_cast<std::size_t>(r)];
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
                parent = AddVertex(parent, rng);
            }
        }

        int AddVertex(const int parent, Rng& rng)
        {
            tree_.vertices.push_back(SnapshotTeam<V>(agents_, parent));
            const int vid = tree_.Size() - 1;
            AddToGroup(vid, rng);
            bool all = true;
            for(auto& a : agents_)
                all = all && a.HasReachGoal();
            if(all)
                solved_ = vid;
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        void AddToGroup(const int vid, Rng& rng)
        {
            const auto& key = tree_[vid].regions;
            for(std::size_t r = 0; r < key.size(); ++r)
            {
                if(key[r] < 0)
                    return;
                const int gid = roadmap_.GoalIndexOfRegion(goal_regions_[r]);
                if(gid != kNone && key[r] != goal_regions_[r] && roadmap_.PathToGoal(key[r], gid).empty())
                    return;  // some robot cannot reach its goal from here
            }
            auto it = groups_.find(key);
            if(it == groups_.end())
            {
                auto paths = Search(key, rng);
                if(!paths)
                    return;
                Group g;
                g.weight = 1000 / PathsCost(roadmap_, *paths, Query(key));
                g.paths  = std::move(*paths);
                it       = groups_.emplace(key, std::move(g)).first;
            }
            it->second.vids.push_back(vid);
        }

        std::vector<RobotAgent<V>>&         agents_;
        const Roadmap&                      roadmap_;
        MultiAgentSearchFn                  search_;
        CooperativeOptions                  opt_;
        std::vector<int>                    goal_regions_;
        TeamTree                            tree_;
        std::map<std::vector<int>, Group>   groups_;
        int                                 solved_ = kNone;
    };
}
