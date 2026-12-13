#pragma once
// {{Name}}: made by `./le new planner {{name}}`. It starts as a goal-biased
// kinodynamic tree search (like rrt.hpp): sample a target, extend the nearest
// vertex towards it. A new algorithm starts in Iterate(); the planner,
// config, test, viewer and benchmark are already wired to this class.
// Iterate() also shows, in the viewer, what each iteration did (debug_draw.hpp).
//
// Standard library and glog only, so it can be tested without the framework
// (tests/algo/{{name}}_test.cpp).

#include "le_planners/algo/anytime.hpp"
#include "le_planners/algo/debug_draw.hpp"
#include "le_planners/algo/nearest_neighbors.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <glog/logging.h>

#include <utility>

namespace le_planners::algo
{
    struct {{Name}}Options
    {
        ExtendParams            extend{};
        double                  goal_bias = 0.05;
        NearestNeighborsOptions nn{};
    };

    template <Vehicle V>
    class {{Name}}
    {
    public:
        {{Name}}(V& vehicle, Disc goal, {{Name}}Options opt = {}) : vehicle_(vehicle), goal_(goal), opt_(opt), nn_(opt.nn) {}

        /// Runs until solved or the termination condition. To make it an anytime
        /// planner, loop until clock.Tick() only and record each better solution
        /// in trace_ (see rrt_star.hpp).
        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0)
            {
                if(!vehicle_.IsStateValid())
                {
                    LOG(ERROR) << "{{name}}: the start state is in collision";
                    return PlanStatus::kInvalidStart;
                }
                AddVertex(kNone);
            }
            debug::Layers({"sample", "nearest vertex"});
            TerminationClock clock(term);
            clock_ = &clock;
            while(!Solved() && !clock.Tick())
                Iterate(rng);
            clock_ = nullptr;
            LOG(INFO) << "{{name}}: " << (Solved() ? "solved" : "not solved") << " after " << iteration_
                      << " iterations, " << tree_.Size() << " vertices";
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        /// One iteration: one sample and one extension towards it.
        void Iterate(Rng& rng)
        {
            ++iteration_;
            Cfg target = vehicle_.SampleCfg(rng);
            if(UniformReal(rng) < opt_.goal_bias)
            {
                target[0] = goal_.x;
                target[1] = goal_.y;
            }
            const int nearest = nn_.Nearest([&](const int k) { return vehicle_.DistanceCfg(target, tree_[k].cfg); });
            const int before  = tree_.Size();
            ExtendFrom(vehicle_, tree_, nearest, XY(target), opt_.extend, rng,
                       [&](const int parent) { return AddVertex(parent); }, [&] { return Solved(); });
            if(debug::Enabled())
            {
                debug::Point("sample", XY(target));
                debug::Point("nearest vertex", XY(tree_[nearest].cfg));
                debug::Value("nearest vertex", nearest);
                debug::Value("new vertices", tree_.Size() - before);
            }
        }

        [[nodiscard]] bool             Solved() const { return solved_ != kNone; }
        [[nodiscard]] const Tree&      GetTree() const { return tree_; }
        [[nodiscard]] const CostTrace& Trace() const { return trace_; }
        [[nodiscard]] Trajectory       Solution() const { return Solved() ? ExtractTrajectory(tree_, solved_) : Trajectory{}; }
        TreeObserver                   observer;  ///< the viewer draws the tree from these hooks

    private:
        int AddVertex(const int parent)
        {
            TreeVertex v;
            v.state  = vehicle_.GetState();
            v.cfg    = vehicle_.GetCfg();
            v.parent = parent;
            v.time   = parent >= 0 ? tree_[parent].time + 1 : 0;
            v.g_cost = parent >= 0 ? tree_[parent].g_cost + PointDistance(XY(v.cfg), XY(tree_[parent].cfg)) : 0;
            tree_.vertices.push_back(std::move(v));
            const int vid = tree_.Size() - 1;
            nn_.Add(vid, [this](const int a, const int b) { return vehicle_.DistanceCfg(tree_[a].cfg, tree_[b].cfg); });
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            if(PointDistance(XY(tree_[vid].cfg), goal_.Center()) < goal_.radius)
            {
                solved_ = vid;
                trace_.Improve(clock_ ? clock_->ElapsedSeconds() : 0, iteration_, tree_[vid].g_cost);
                if(observer.on_solution_improved)
                    observer.on_solution_improved(tree_, vid, tree_[vid].g_cost);
            }
            return vid;
        }

        V&                      vehicle_;
        Disc                    goal_;
        {{Name}}Options         opt_;
        Tree                    tree_;
        NearestNeighbors        nn_;
        int                     solved_    = kNone;
        long                    iteration_ = 0;
        CostTrace               trace_;
        const TerminationClock* clock_ = nullptr;
    };
}
