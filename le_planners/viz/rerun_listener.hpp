#pragma once
// Rerun visualisation of a planning run, in 3-D, in the style of the papers'
// figures: a floor, obstacles extruded 2 high, cars as a body on four wheels
// (Vehicle::VisualParts), goals as black discs labelled G<i>. z is up.
//
// Entity paths:
//   world/scene/ground, obstacles, walls, goals (+ goals/labels)                       (static)
//   world/abstraction/edges, world/abstraction/nodes                                    (static)
//   world/planner/tree/robot_<r>/batch_<k>        on timeline "frame"
//   world/planner/discrete/robot_<r>                                                   (static)
//   world/solution/robot_<r>/path                                                      (static)
//   world/robots/robot_<r>/<part>   mesh (static) and pose: at the start at 0, then
//                                   while the solution plays (PlaySolution)
//   world/objects/<name>            mesh (static) and pose while the solution plays
//   metrics/summary                                                                    (static)
//
// ./le lays the viewer out as two 3-D panels (scripts/le_blueprint.py): Search
// (scene, abstraction, planner, solution path) and Solution (scene, solution
// path, robots, objects).
//
// Timelines: "frame" is the whole run, the tree batches while planning and then
// one frame per solution step; "step" is the solution step alone.

#include "le_planners/planning/planner.hpp"

#include <functional>
#include <memory>
#include <string>

namespace le_planners::viz
{
    struct RerunOptions
    {
        std::string mode       = "none";  // none | spawn | connect | save
        std::string address;              // connect (default: $LE_RERUN_ADDR or 127.0.0.1:9876)
        std::string save_path  = "out/le_planners.rrd";
        int         tree_batch = 200;     // edges per logged batch
        double      step_seconds = 0.05;  // pause per solution step when playing to a live viewer
        std::string recording_id;         // default: $LE_RERUN_RECORDING_ID, else a new one
        std::string page;                 // the viewer's web page, shown while playing ($LE_VIZ_PAGE)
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
