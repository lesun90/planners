#pragma once
// Rerun visualisation of a planning run, in 3-D, in the style of the papers'
// figures: a floor, obstacles extruded 2 high, cars as a body on four wheels
// (Vehicle::VisualParts), goals as black discs labelled G<i>. z is up.
//
// One timeline, "time": seconds since the run started (without the time it was
// paused). The tree grows on it while the planner runs; then the solution plays.
// Every glog message (LOG(INFO), LOG(ERROR), ...) goes to "log" at its time, so
// a replay of the planning shows each message with the tree as it was then.
//
// Entity paths:
//   world/scene/ground, obstacles, walls, goals (+ goals/labels)       (static)
//   world/abstraction/edges, world/abstraction/nodes                    (static)
//   world/planner/tree/robot_<r>    one row of new edges per iteration: the view
//                                   shows every row up to the time cursor
//   world/planner/tree_now/robot_<r>/<k>
//                                   trees that rewire (RRT*): the whole tree as it
//                                   was at a time, one entity per snapshot. Each
//                                   snapshot hides the one before (and the rows of
//                                   tree/robot_<r>) with a transform that shrinks
//                                   it under the floor: transforms are taken at
//                                   the time cursor, so the view shows the tree
//                                   of that time, live and in a replay.
//   world/planner/best/robot_<r>/<k> anytime planners: the best path so far, the
//                                   same way, one entity per improvement
//   progress/best_cost/robot_<r>    the best cost over time (Scalar)
//   world/planner/discrete/robot_<r>                                    (static)
//   world/solution/robot_<r>/path                                       (static)
//   world/robots/robot_<r>/<part>   mesh (static) and pose: at the start at 0,
//                                   then while the solution plays (PlaySolution)
//   world/objects/<name>            mesh (static) and pose while the solution plays
//   log                             the glog messages (TextLog)
//   result                          the planner's summary                (static)
//
// ./le lays the viewer out as one 3-D view of world/, the log and the result
// (scripts/le_blueprint.py).

#include "le_planners/planning/planner.hpp"

#include <functional>
#include <memory>
#include <string>

namespace le_planners::viz
{
    struct RerunOptions
    {
        std::string             mode = "none";                    // none | spawn | connect | save
        std::string             address;                          // connect (default: $LE_RERUN_ADDR or 127.0.0.1:9876)
        std::string             save_path = "out/le_planners.rrd";  // save
        std::string             also_save;                        // spawn, connect: also record to this file
        int                     tree_batch   = 5000;              // log new tree edges at the latest after this many
        double                  step_seconds = 0.05;              // pause per solution step when playing to a live viewer
        std::function<double()> clock;                            // seconds since the run started (default: since creation)
        std::string             recording_id;                     // default: $LE_RERUN_RECORDING_ID, else a new one
        std::string             page;                             // the viewer's web page, shown while playing ($LE_VIZ_PAGE)
    };

    /// A PlannerListener that can also play the solution back.
    class Visualizer : public PlannerListener
    {
    public:
        /// Drives the robots along the solution of the last OnFinish, one step
        /// every `step_seconds` for a live viewer (spawn, connect), at once for a
        /// recording (save). When `stop` returns true, the rest is logged at once.
        virtual void PlaySolution(const std::function<bool()>& stop) = 0;
    };

    /// Creates the listener, or nullptr for mode "none". Throws ConfigError for
    /// an unknown mode, or for "spawn" inside a container. $LE_RERUN_APP_ID
    /// replaces `app_id`: ./le sets it, with $LE_RERUN_RECORDING_ID, to the ids
    /// its viewer layout (scripts/le_blueprint.py) is sent for.
    [[nodiscard]] std::unique_ptr<Visualizer> MakeRerunListener(const RerunOptions& opt, const std::string& app_id);
}
