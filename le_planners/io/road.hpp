#pragma once
// Roads (le_planners/proto/road.proto, data/road/) to a Scene.

#include "le_planners/io/paths.hpp"
#include "le_planners/proto/road.pb.h"
#include "le_planners/scene/scene.hpp"

namespace le_planners::io
{
    /// The road, what stands on it, and one car's start and goal. Scene::road
    /// has them in SL, for planners that work along the road. For the others,
    /// walls follow the edges of the road, and the goal is a disc, and with
    /// `stop` also a pose with the gap as the region of the car's footprint.
    [[nodiscard]] Scene LoadRoadScene(const config::RoadScene& src, const PathResolver& paths);
}
