#pragma once
// Coordinated expansion (withduong.com/research/multi-mp): robots are
// expanded in sequence, earlier robots' trajectories acting as moving
// obstacles, guided by multi-agent routes as in [JAIR18]
// (docs/papers/README.md). Groups of joint
// region tuples guided by multi-agent paths; each robot plans with
// FollowReserved along its discrete path, avoiding the robots planned before
// it. Standard library only.

#include "le_planners/algo/follow_reserved.hpp"
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/team.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <numeric>
#include <optional>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    struct CoordinatedOptions
    {
        double                select_penalty = 0.1;
        double                goal_tolerance = 5;    // IsSolved distance
        FollowReservedOptions follow{};
    };

    template <Vehicle V>
    class CoordinatedPlanner
    {
    public:
        Metrics* metrics = nullptr;
        /// Called after every Extend with the current per-robot trajectories.
        std::function<void(const TeamSolution&)> on_progress;
        /// The viewer's hooks for robot r's tree in a round (FollowReserved).
        std::function<FollowReservedHooks(int robot)> hooks_for;

        CoordinatedPlanner(std::vector<RobotAgent<V>>& agents, const Roadmap& roadmap, MultiAgentSearchFn search,
                           CoordinatedOptions opt = {})
            : agents_(agents), roadmap_(roadmap), search_(std::move(search)), opt_(opt)
        {
            for(auto& a : agents_)
                goal_regions_.push_back(roadmap_.Locate(a.Goal().Center()));
            order_.resize(agents_.size());
            std::iota(order_.begin(), order_.end(), 0);
            final_.resize(agents_.size());
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(groups_.empty() && !initialized_)
            {
                initialized_ = true;
                std::vector<std::vector<int>> hist(agents_.size());
                for(std::size_t r = 0; r < agents_.size(); ++r)
                {
                    auto& v = agents_[r].GetVehicle();
                    if(!v.IsStateValid())
                        return PlanStatus::kInvalidStart;
                    hist[r].push_back(Store(v.GetState(), v.GetCfg()));
                }
                if(!AddGroupData(hist, rng))
                    return PlanStatus::kFailed;
            }
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
            {
                auto* entry = SelectGroup();
                if(!entry)
                    return PlanStatus::kFailed;
                const std::vector<int> key = entry->first;
                if(!Extend(key, rng))
                    continue;  // group was erased
                auto& g = groups_.at(key);
                g.weight *= opt_.select_penalty;
                if(g.weight < kSqrtEpsilon)
                {
                    for(auto& [k, other] : groups_)
                        other.weight /= opt_.select_penalty;
                    if(auto paths = Search(key, rng))
                    {
                        g.paths  = std::move(*paths);
                        g.weight = 1000 / PathsCost(roadmap_, g.paths, {key, goal_regions_});
                    }
                }
            }
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        [[nodiscard]] bool Solved() const
        {
            for(std::size_t r = 0; r < agents_.size(); ++r)
            {
                if(final_[r].empty())
                    return false;
                if(PointDistance(XY(arena_[static_cast<std::size_t>(final_[r].back())].second),
                                 agents_[r].Goal().Center()) > opt_.goal_tolerance)
                    return false;
            }
            return true;
        }

        [[nodiscard]] TeamSolution Solution() const
        {
            TeamSolution sol;
            sol.robots.resize(agents_.size());
            for(std::size_t r = 0; r < agents_.size(); ++r)
                for(const int id : final_[r])
                {
                    sol.robots[r].states.push_back(arena_[static_cast<std::size_t>(id)].first);
                    sol.robots[r].cfgs.push_back(arena_[static_cast<std::size_t>(id)].second);
                }
            PadToSameLength(sol);
            return sol;
        }

    private:
        struct Group
        {
            std::vector<std::vector<std::vector<int>>> datas;  // per data: per robot history (arena ids)
            double                                     weight = 0;
            MultiAgentPaths                            paths;
        };

        int Store(State s, const Cfg& c)
        {
            arena_.emplace_back(std::move(s), c);
            return static_cast<int>(arena_.size()) - 1;
        }
        [[nodiscard]] const Cfg& CfgOf(const int id) const { return arena_[static_cast<std::size_t>(id)].second; }

        std::optional<MultiAgentPaths> Search(const std::vector<int>& inits, Rng& rng)
        {
            ScopedTimer t(metrics, "FindPathTime");
            if(metrics)
                metrics->Add("NrFindPath", 1);
            MultiAgentQuery q{inits, goal_regions_};
            auto            paths = search_(q, rng);
            if(!IsSolved(paths, q))
                return std::nullopt;
            return paths;
        }

        std::pair<const std::vector<int>, Group>* SelectGroup()
        {
            std::pair<const std::vector<int>, Group>* best  = nullptr;
            double                                    wbest = -kInfinity;
            for(auto& entry : groups_)
                if(entry.second.weight > wbest)
                {
                    wbest = entry.second.weight;
                    best  = &entry;
                }
            return best;
        }

        bool AddGroupData(const std::vector<std::vector<int>>& hist, Rng& rng)
        {
            std::vector<int> key(hist.size());
            for(std::size_t r = 0; r < hist.size(); ++r)
                key[r] = roadmap_.Locate(XY(CfgOf(hist[r].back())));
            auto it = groups_.find(key);
            if(it == groups_.end())
            {
                auto paths = Search(key, rng);
                if(!paths)
                    return false;
                Group g;
                g.weight = 1000 / PathsCost(roadmap_, *paths, {key, goal_regions_});
                g.paths  = std::move(*paths);
                it       = groups_.emplace(key, std::move(g)).first;
            }
            it->second.datas.push_back(hist);
            return true;
        }

        ReservationTable Reserve(const std::vector<std::vector<int>>& data,
                                 const std::vector<std::vector<int>>& planned) const
        {
            ReservationTable table(agents_.size());
            for(std::size_t r = 0; r < agents_.size(); ++r)
            {
                if(!planned[r].empty())
                    for(const int id : planned[r])
                        table[r].push_back(XY(CfgOf(id)));
                else
                    table[r].push_back(XY(CfgOf(data[r].back())));
            }
            return table;
        }

        /// Returns false if the group was erased.
        bool Extend(const std::vector<int>& key, Rng& rng)
        {
            const Group& g    = groups_.at(key);
            const auto   data = g.datas[static_cast<std::size_t>(UniformInt(rng, 0, static_cast<long>(g.datas.size()) - 1))];
            const auto   gpaths = g.paths;
            const std::size_t n = agents_.size();

            std::vector<std::vector<int>> planned(n);
            std::vector<bool>             solved(n, false);
            for(std::size_t r = 0; r < n; ++r)
                agents_[r].SetPath(gpaths[r]);
            Shuffle(rng, order_);

            auto table    = Reserve(data, planned);
            bool allsolve = true;
            for(const int ri : order_)
            {
                const std::size_t r     = static_cast<std::size_t>(ri);
                const State&      start = arena_[static_cast<std::size_t>(data[r].back())].first;
                const auto        res   = agents_[r].FollowRegionPath(start, table, rng, metrics, opt_.follow,
                                                                        hooks_for ? hooks_for(ri) : FollowReservedHooks{});
                if(!res.has_valid_path)
                {
                    groups_.erase(key);
                    return false;
                }
                for(std::size_t k = 0; k < res.trajectory.cfgs.size(); ++k)
                    planned[r].push_back(Store(res.trajectory.states[k], res.trajectory.cfgs[k]));
                solved[r] = res.solved_to_goal;
                table     = Reserve(data, planned);
                if(!solved[r])
                    allsolve = false;
            }

            int max_size = -1;
            if(allsolve)
                for(const auto& p : planned)
                    max_size = std::max(max_size, static_cast<int>(p.size()));

            std::vector<std::vector<int>> hist = data;
            for(int index = 0;; ++index)
            {
                bool                          stop = false;
                std::vector<std::vector<int>> next(n);
                for(std::size_t r = 0; r < n && !stop; ++r)
                {
                    if(index >= static_cast<int>(planned[r].size()) && !solved[r])
                    {
                        stop = true;  // never add a half-updated step
                        break;
                    }
                    next[r] = data[r];
                    for(int k = 1; k <= index; ++k)
                        next[r].push_back(planned[r][static_cast<std::size_t>(
                            std::min(k, static_cast<int>(planned[r].size()) - 1))]);
                }
                if(stop)
                    break;
                hist = std::move(next);
                if(!AddGroupData(hist, rng))
                    break;
                if(index + 1 >= max_size && allsolve)
                    break;
            }
            final_ = hist;
            if(on_progress)
                on_progress(Solution());
            return groups_.contains(key);
        }

        std::vector<RobotAgent<V>>&              agents_;
        const Roadmap&                           roadmap_;
        MultiAgentSearchFn                       search_;
        CoordinatedOptions                       opt_;
        std::vector<int>                         goal_regions_;
        std::vector<int>                         order_;
        std::vector<std::pair<State, Cfg>>       arena_;
        std::map<std::vector<int>, Group>        groups_;
        std::vector<std::vector<int>>            final_;
        bool                                     initialized_ = false;
    };
}
