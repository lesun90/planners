#include "le_planners/robots/vehicle.hpp"

namespace le_planners
{
    std::vector<Polygon> Vehicle::FootprintOfState(const State& s) const
    {
        return Footprint(Cfg{s.size() > 0 ? s[0] : 0, s.size() > 1 ? s[1] : 0, s.size() > 2 ? s[2] : 0});
    }
}
