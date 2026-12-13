#pragma once
// Command-line changes to a RunConfig: "path=value" assignments, where the path
// names fields as in the config file.
//
//   seed=3                               RunConfig.seed
//   termination.max_seconds=30           a nested field
//   scene.multi_robot.num_robots=3       a field inside the scene source
//   coop.min_steps=30                    a field of the planner's config
//   min_steps=30                         the same: a name that is not a RunConfig
//                                        field belongs to the selected planner
//   coop.search.sipp={}                  select a component, with its options
//   coop.abstraction.prm.num_neighbors=12

#include "le_planners/proto/run_config.pb.h"

#include <google/protobuf/message.h>

#include <string>

namespace le_planners::io
{
    /// Applies one "path=value" assignment to `msg`. The value is protobuf text
    /// format for the field: a number, true/false, an enum name, a string (quotes
    /// optional), a message `{ x: 1 y: 2 }` or a list `[1, 2]`. A repeated field
    /// is replaced, not appended to. Setting a oneof member selects it; walking
    /// through a member of a oneof that selects another one is an error. Throws
    /// ConfigError with the valid field names when the path or the value is wrong.
    void ApplyOverride(google::protobuf::Message& msg, const std::string& assignment);

    /// ApplyOverride for a RunConfig, where a path whose first name is not a
    /// RunConfig field is taken as a field of the selected planner.
    void ApplyOverride(config::RunConfig& cfg, const std::string& assignment);

    /// Selects planner `name` (a member of RunConfig's `planner` oneof) with its
    /// default config. Keeps the config if it already selects that planner; an
    /// error if it selects another one.
    void SelectPlanner(config::RunConfig& cfg, const std::string& name);

    /// Name of the selected planner, or "" when the config has none.
    [[nodiscard]] std::string PlannerName(const config::RunConfig& cfg);

    /// The selected planner's config message, or nullptr.
    [[nodiscard]] const google::protobuf::Message* PlannerConfig(const config::RunConfig& cfg);
}
