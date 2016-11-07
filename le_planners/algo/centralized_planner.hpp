#pragma once
// Composite-space RRT for teams: the centralized baseline in [ICAPS17] and
// [JAIR18] (docs/papers/README.md).
// Standard library only.

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/robot_agent.hpp"
#include "le_planners/algo/team.hpp"

#include <vector>

namespace le_planners::algo
{
    struct CentralizedOptions
    {
        int    min_steps      = 20;
        int    max_steps      = 100;
        double robot_min_dist = 5.0;
    };

    template <Vehicle V>
    class CentralizedPlanner
    {
    public:
        TeamObserver observer;
        Metrics*     metrics = nullptr;

        CentralizedPlanner(std::vector<RobotAgent<V>>& agents, CentralizedOptions opt = {})
            : agents_(agents), opt_(opt)
        {
        }

        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0)
            {
                for(auto& a : agents_)
                    if(!a.GetVehicle().IsStateValid())
                        return PlanStatus::kInvalidStart;
                AddVertex(kNone);
            }
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
            {
                for(auto& a : agents_)
                {
                    a.GenerateRandomTarget(rng);
                    if(UniformReal(rng) < 0.1)
                        a.SampleNextTargetAtGoal(rng);
                }
                Extend(SelectVertex(), rng);
            }
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        [[nodiscard]] bool            Solved() const { return solved_ != kNone; }
        [[nodiscard]] const TeamTree& GetTree() const { return tree_; }
        [[nodiscard]] TeamSolution    Solution() const { return Solved() ? tree_.Extract(solved_) : TeamSolution{}; }

    private:
        int SelectVertex() const
        {
            int    best  = 0;
            double dbest = kInfinity;
            for(int i = tree_.Size() - 1; i >= 0; --i)  // newest first
            {
                double s = 0;
                for(std::size_t r = 0; r < agents_.size(); ++r)
                    s += PointDistance(agents_[r].Target(), XY(tree_[i].cfgs[r]));
                if(s < dbest)
                {
                    dbest = s;
                    best  = i;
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
            int parent = vid;
            for(int i = 0; i < nr_steps && !Solved(); ++i)
            {
                for(auto& a : agents_)
                    a.SteerToTarget(rng);
                bool valid;
                {
                    ScopedTimer t(metrics, "ValidateCheckTime");
                    valid = TeamValid<V>(agents_, opt_.robot_min_dist, false, metrics);
                }
                if(!valid)
                    return;
                parent = AddVertex(parent);
                bool all = true;
                for(auto& a : agents_)
                    all = all && a.HasReachTarget();
                if(all)
                    return;
            }
        }

        int AddVertex(const int parent)
        {
            tree_.vertices.push_back(SnapshotTeam<V>(agents_, parent));
            const int vid = tree_.Size() - 1;
            bool      all = true;
            for(auto& a : agents_)
                all = all && a.HasReachGoal();
            if(all)
                solved_ = vid;
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        std::vector<RobotAgent<V>>& agents_;
        CentralizedOptions          opt_;
        TeamTree                    tree_;
        int                         solved_ = kNone;
    };
}
