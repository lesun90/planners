#pragma once
// INTERACT: interactive search for action and motion planning.
//
// Paper: [JETAI16] Interactive Search for Action and Motion Planning with Dynamics,
// JETAI 28, 2016 (docs/papers/PaperJETAI16.pdf)
//
// A motion tree is expanded in the hybrid space (robot state + object poses).
// Vertices are grouped by their discrete state (robot room, carried object,
// object rooms). Each group asks a classical planner (fast-downward) for an
// action plan and expands towards completing the first action, guided by
// region groups whose cost comes from A* over a room/door decomposition.

#include "le_planners/algo/graph_search.hpp"
#include "le_planners/algo/integration.hpp"
#include "le_planners/algo/pid.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/tamp/action.hpp"
#include "le_planners/tamp/classical_planner.hpp"
#include "le_planners/tamp/problem.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace le_planners::tamp
{
    enum class TampMode
    {
        kNew,   // JETAI'16
        kSmap,
        kOne,
    };

    struct TampOptions
    {
        TampMode    mode = TampMode::kNew;
        std::string domain_pddl;  // contents of the PDDL domain
    };

    class TampPlanner
    {
    public:
        TampPlanner(Problem problem, std::unique_ptr<ClassicalPlanner> classical, TampOptions opt);
        ~TampPlanner();

        algo::PlanStatus Run(const algo::Termination& term, algo::Rng& rng);

        [[nodiscard]] bool Solved() const { return vid_at_goal_ >= 0; }

        struct Step
        {
            std::vector<double> state;     // robot (5) + 3 per object
            int                 attached = algo::kNone;
        };
        /// Root -> goal states of the solution (empty if unsolved).
        [[nodiscard]] std::vector<Step> Solution() const;
        /// World pose of object i in a hybrid state.
        [[nodiscard]] Cfg ObjectPose(const std::vector<double>& cs, int i, int attached) const;
        [[nodiscard]] const Problem& GetProblem() const { return problem_; }
        [[nodiscard]] const algo::Metrics& GetMetrics() const { return metrics_; }

        std::function<void(const Point2& from, const Point2& to)> on_edge;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
        Problem               problem_;
        int                   vid_at_goal_ = algo::kNone;
        algo::Metrics         metrics_;
    };

    [[nodiscard]] TampMode ParseMode(const std::string& s);
}
