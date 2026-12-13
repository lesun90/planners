#pragma once
// Kinodynamic RRT with feedback steering (LaValle & Kuffner, 2001); the
// unguided baseline in [IROS14] and [JAIR18] (see docs/papers/README.md).
// Standard library and glog: logs every iteration (LOG(INFO)).

#include "le_planners/algo/nearest_neighbors.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/vehicle.hpp"

#include <glog/logging.h>

#include <iomanip>
#include <utility>

namespace le_planners::algo
{
    struct RrtOptions
    {
        ExtendParams            extend{};
        double                  goal_bias = 0.05;
        NearestNeighborsOptions nn{};  ///< GNAT by default; same answers as a linear scan
    };

    template <Vehicle V>
    class Rrt
    {
    public:
        Rrt(V& vehicle, Disc goal, RrtOptions opt = {}) : vehicle_(vehicle), goal_(goal), opt_(opt), nn_(opt.nn) {}

        /// Adds the root from the vehicle's current state. Returns false if invalid.
        bool Initialize()
        {
            if(!vehicle_.IsStateValid())
                return false;
            AddVertex(kNone);
            return true;
        }

        /// Runs until solved or termination. Returns the status.
        PlanStatus Run(const Termination& term, Rng& rng)
        {
            if(tree_.Size() == 0 && !Initialize())
            {
                LOG(ERROR) << "rrt: the start state is in collision";
                return PlanStatus::kInvalidStart;
            }
            TerminationClock clock(term);
            while(!Solved() && !clock.Tick())
                Iterate(rng);
            if(Solved())
                LOG(INFO) << "rrt: solved after " << iteration_ << " iterations: " << tree_.Size() << " vertices, "
                          << tree_.PathTo(solved_).size() << " on the path";
            else
                LOG(INFO) << "rrt: not solved after " << iteration_ << " iterations: " << tree_.Size() << " vertices";
            return Solved() ? PlanStatus::kSolved : PlanStatus::kNotSolved;
        }

        /// One sample and one extension towards it. Logs what it did.
        void Iterate(Rng& rng)
        {
            ++iteration_;
            Cfg        target = vehicle_.SampleCfg(rng);
            const bool goal   = UniformReal(rng) < opt_.goal_bias;
            if(goal)
            {
                target[0] = goal_.x;
                target[1] = goal_.y;
            }
            const int  nearest = nn_.Nearest([&](const int k) { return vehicle_.DistanceCfg(target, tree_[k].cfg); });
            const int  before  = tree_.Size();
            ExtendStop why;
            ExtendFrom(vehicle_, tree_, nearest, XY(target), opt_.extend, rng,
                       [&](const int parent) { return AddVertex(parent); }, [&] { return Solved(); }, &why);
            const Cfg& from = tree_[nearest].cfg;
            // LOG_IF: no time to build the message when INFO is off (--minloglevel, ./le run --no-log).
            LOG_IF(INFO, FLAGS_minloglevel <= google::GLOG_INFO) << std::fixed << std::setprecision(1) << "rrt iteration " << iteration_ << ": target ("
                      << target[0] << ", " << target[1] << ")" << (goal ? " = goal" : "") << ", nearest vertex "
                      << nearest << " (" << from[0] << ", " << from[1] << "): +" << tree_.Size() - before
                      << " vertices, " << ToString(why);
        }

        [[nodiscard]] bool              Solved() const { return solved_ != kNone; }
        [[nodiscard]] int               SolvedVertex() const { return solved_; }
        [[nodiscard]] const Tree&       GetTree() const { return tree_; }
        [[nodiscard]] Trajectory        Solution() const { return Solved() ? ExtractTrajectory(tree_, solved_) : Trajectory{}; }
        TreeObserver                    observer;

    private:
        int AddVertex(const int parent)
        {
            TreeVertex v;
            v.state  = vehicle_.GetState();
            v.cfg    = vehicle_.GetCfg();
            v.parent = parent;
            v.time   = parent >= 0 ? tree_[parent].time + 1 : 0;
            tree_.vertices.push_back(std::move(v));
            const int vid = tree_.Size() - 1;
            nn_.Add(vid, [this](const int a, const int b) { return vehicle_.DistanceCfg(tree_[a].cfg, tree_[b].cfg); });
            if(PointDistance(XY(tree_[vid].cfg), goal_.Center()) < goal_.radius)
                solved_ = vid;
            if(observer.on_vertex_added)
                observer.on_vertex_added(tree_, vid);
            return vid;
        }

        V&               vehicle_;
        Disc             goal_;
        RrtOptions       opt_;
        Tree             tree_;
        NearestNeighbors nn_;
        int              solved_    = kNone;
        long             iteration_ = 0;
    };
}
