#pragma once
// Room/door-aware decomposition of the TAMP workspace ([JETAI16];
// docs/papers/README.md): depots and doors are special regions, free space
// is triangulated around them; A* over the regions gives the cost of moving
// towards a room's depot through a given door.

#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/tamp/action.hpp"
#include "le_planners/tamp/problem.hpp"

#include <vector>

namespace le_planners::tamp
{
    class Decomposition
    {
    public:
        enum class RegionType
        {
            kNone,
            kDepot,
            kDoor
        };
        struct Region
        {
            Polygon             shape;
            Point2              center{};
            RegionType          type  = RegionType::kNone;
            int                 label = algo::kNone;  // room (triangles, depots) or door id
            bool                valid = true;
            std::vector<int>    neighbors;
            std::vector<double> weights;
        };

        /// Regions 0..nrooms-1 are depots, then doors, then triangles.
        [[nodiscard]] static Decomposition Build(const Problem& problem);

        [[nodiscard]] int                        Locate(const Point2& p) const;
        [[nodiscard]] const std::vector<Region>& Regions() const { return regions_; }
        [[nodiscard]] std::size_t                NumRegions() const { return regions_.size(); }
        [[nodiscard]] static int                 DepotRegion(const int room) { return room; }

        /// Cost of reaching the depot of `a.to_room` from region `from`, moving
        /// only through a.from_room, a.to_room and the doors between them
        /// (kInfinity if unreachable).
        [[nodiscard]] double PathCost(int from, const Action& a, const Problem& problem) const;

    private:
        std::vector<Region>  regions_;
        std::vector<Polygon> shapes_;
        TriDecomposition     locator_;  // grid + cell map
    };
}
