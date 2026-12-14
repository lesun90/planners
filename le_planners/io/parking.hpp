#pragma once
// Parking lots (le_planners/proto/parking.proto, data/parking/) to a Scene.

#include "le_planners/io/paths.hpp"
#include "le_planners/proto/parking.pb.h"
#include "le_planners/scene/scene.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace le_planners::io
{
    /// One space of a lot.
    struct ParkingSpace
    {
        std::string         name;      ///< row name + number, e.g. "B4"
        std::vector<Point2> corners;   ///< counter-clockwise; corners[0] -> corners[1] is the aisle side
        Cfg                 nose_in{}; ///< the centre, heading in (parallel: along the row)
        bool                parallel = false;
        bool                free     = false;
    };

    /// The spaces of a lot, row by row.
    [[nodiscard]] std::vector<ParkingSpace> ParkingSpaces(const config::ParkingLot& lot);

    /// The lot, its parked cars and obstacles, and one car's start and goal
    /// pose: the centre of `space`, nose in, reversed in or parallel, with the
    /// space as the region its footprint must end inside.
    /// `seed` draws the start's jitter (start_jitter_m, start_jitter_deg).
    [[nodiscard]] Scene LoadParkingScene(const config::ParkingScene& src, const PathResolver& paths,
                                         std::uint64_t seed = 1);
}
