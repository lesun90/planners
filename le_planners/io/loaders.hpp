#pragma once
// Readers for the scene text formats (data/) and for the protobuf configs.

#include "le_planners/io/paths.hpp"
#include "le_planners/proto/run_config.pb.h"
#include "le_planners/scene/scene.hpp"

#include <google/protobuf/message.h>

#include <istream>
#include <string>

namespace le_planners::io
{
    /// Parses any message from protobuf text format. Unknown fields are errors.
    void LoadTextProto(const std::string& path, google::protobuf::Message& msg);

    /// Parses a `RunConfig` (protobuf text format, configs/*.conf). Unknown
    /// fields are errors.
    [[nodiscard]] config::RunConfig LoadRunConfig(const std::string& path);

    /// Reads one polygon: `n x0 y0 ... x(n-1) y(n-1)` followed by `h z0 ... z(h-1)`
    /// when `with_heights` (heights are ignored). Result is counter-clockwise.
    [[nodiscard]] Polygon ReadPolygon(std::istream& in, bool with_heights);

    /// Multi-robot scene + query files (data/multi_robot*).
    [[nodiscard]] Scene LoadMultiRobotScene(const config::MultiRobotScene& src, const PathResolver& paths);

    /// Waypoint-following scene: obstacles + grid + start.
    [[nodiscard]] Scene LoadFollowScene(const config::FollowScene& src, const PathResolver& paths);
}
