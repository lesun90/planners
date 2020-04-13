#pragma once
// Rerun visualisation of a planning run.
//
// Entity paths:
//   world/scene/obstacles, world/scene/walls, world/scene/goals, world/scene/starts   (static)
//   world/abstraction/edges, world/abstraction/nodes                                    (static)
//   world/planner/tree/robot_<r>/batch_<k>        on timeline "expansion"
//   world/planner/discrete/robot_<r>                                                   (static)
//   world/solution/robot_<r>/path                                                      (static)
//   world/robots/robot_<r>/body, world/objects/<name>/body   on timeline "step"
//   metrics/<name>, metrics/summary

#include "le_planners/planning/planner.hpp"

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
    };

    /// Creates the listener, or nullptr for mode "none". Throws ConfigError for
    /// an unknown mode, or for "spawn" inside a container.
    [[nodiscard]] std::unique_ptr<PlannerListener> MakeRerunListener(const RerunOptions& opt, const std::string& app_id);
}
