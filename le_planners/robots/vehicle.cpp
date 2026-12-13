#include "le_planners/robots/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace le_planners
{
    std::vector<Polygon> Vehicle::FootprintOfState(const State& s) const
    {
        return Footprint(Cfg{s.size() > 0 ? s[0] : 0, s.size() > 1 ? s[1] : 0, s.size() > 2 ? s[2] : 0});
    }

    std::vector<VisualPart> Vehicle::VisualParts(const State& s) const
    {
        return BoxesOnWheels(FootprintOfState(s), s.size() > 2 ? s[2] : 0);
    }

    std::vector<VisualPart> BoxesOnWheels(const std::vector<Polygon>& polys, const double heading)
    {
        std::vector<VisualPart> parts;
        const double            hx = std::cos(heading), hy = std::sin(heading);
        for(std::size_t i = 0; i < polys.size(); ++i)
        {
            const auto& v = polys[i].Vertices();
            if(v.size() < 3)
                continue;
            // Axis: the longest edge, pointing the way the vehicle heads; extents:
            // the vertices projected on it and across it.
            double ux = 1, uy = 0, longest = -1;
            for(std::size_t k = 0; k < v.size(); ++k)
            {
                const auto&  a = v[k];
                const auto&  b = v[(k + 1) % v.size()];
                const double d = std::hypot(b[0] - a[0], b[1] - a[1]);
                if(d > longest && d > 0)
                {
                    longest = d;
                    ux      = (b[0] - a[0]) / d;
                    uy      = (b[1] - a[1]) / d;
                }
            }
            if(ux * hx + uy * hy < 0)
                ux = -ux, uy = -uy;
            double lo_u = std::numeric_limits<double>::max(), hi_u = -lo_u, lo_v = lo_u, hi_v = -lo_u;
            for(const auto& p : v)
            {
                const double pu = p[0] * ux + p[1] * uy;
                const double pv = -p[0] * uy + p[1] * ux;
                lo_u = std::min(lo_u, pu), hi_u = std::max(hi_u, pu);
                lo_v = std::min(lo_v, pv), hi_v = std::max(hi_v, pv);
            }
            const double length = hi_u - lo_u, width = hi_v - lo_v;
            const double cu = 0.5 * (lo_u + hi_u), cv = 0.5 * (lo_v + hi_v);
            const auto   world = [&](const double lu, const double lv) {
                return std::pair{(cu + lu) * ux - (cv + lv) * uy, (cu + lu) * uy + (cv + lv) * ux};
            };
            // A box on four wheels, all inside the footprint.
            const double r      = std::min({0.5, 0.3 * width, 0.25 * length});
            const double t      = std::min(0.2, 0.15 * width);
            const double height = std::clamp(0.7 * width, 0.5, 1.0);
            const auto [x, y]   = world(0, 0);
            const std::string name = "body_" + std::to_string(i);
            parts.push_back({.name   = name,
                             .shape  = VisualPart::Shape::kBox,
                             .x      = x,
                             .y      = y,
                             .z      = r + 0.5 * height,
                             .yaw    = std::atan2(uy, ux),
                             .length = length,
                             .width  = width - 2 * t,
                             .height = height});
            int w = 0;
            for(const double lu : {-0.5 * length + r, 0.5 * length - r})
                for(const double lv : {-0.5 * width + 0.5 * t, 0.5 * width - 0.5 * t})
                {
                    const auto [wx, wy] = world(lu, lv);
                    parts.push_back({.name   = name + "_wheel_" + std::to_string(w++),
                                     .shape  = VisualPart::Shape::kWheel,
                                     .x      = wx,
                                     .y      = wy,
                                     .z      = r,
                                     .yaw    = std::atan2(uy, ux),
                                     .length = 2 * r,
                                     .width  = t,
                                     .height = 2 * r});
                }
        }
        return parts;
    }
}
