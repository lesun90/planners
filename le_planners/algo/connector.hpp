#pragma once
// Connectors: the exact local planners ("steering functions") that optimal
// tree planners such as RRT* need. Standard library only.
//
// A Vehicle (vehicle.hpp) can only be steered towards a position and
// simulated forward; it cannot join two given configurations exactly. RRT*
// must, to choose a parent and to rewire. A connector does it, ignoring
// obstacles: the planner checks the path it returns against the robot
// (Vehicle::SetStateFromCfg, IsStateValid).
//
// A connector C works if it has:
//   C::Path c.Connect(a, b)   the path from configuration a to b
//   double  path.Length()     its cost; kInfinity if a cannot reach b
//   Cfg     path.At(s)        the configuration at arc length s in [0, Length()]
// Sub-paths of a connector's paths must be its paths too (optimal
// substructure): RRT* cuts a long path at its step size.
//
// Two connectors are here; Reeds-Shepp (forward and backward) is in
// reeds_shepp.hpp. Others (e.g. a shooting method for a dynamic model) need
// only the same three members.

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <numbers>

namespace le_planners::algo
{
    template <typename C>
    concept Connector = requires(const C& c, const Cfg& a, const Cfg& b) {
        typename C::Path;
        { c.Connect(a, b) } -> std::convertible_to<typename C::Path>;
    } && requires(const typename C::Path& p, double s) {
        { p.Length() } -> std::convertible_to<double>;
        { p.At(s) } -> std::convertible_to<Cfg>;
    };

    /// Straight lines in the plane; the heading turns along the line, the
    /// shorter way round. The cost is the length in (x, y): a holonomic robot.
    struct StraightLineConnector
    {
        struct Path
        {
            Cfg    a{}, b{};
            double turn   = 0;  ///< heading change from a to b, in [-pi, pi)
            double length = 0;

            [[nodiscard]] double Length() const { return length; }
            [[nodiscard]] Cfg    At(const double s) const
            {
                const double f = length > 0 ? std::clamp(s / length, 0.0, 1.0) : 1.0;
                return {a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                        AngleNormalize(a[2] + f * turn, -std::numbers::pi)};
            }
        };

        [[nodiscard]] Path Connect(const Cfg& a, const Cfg& b) const
        {
            const double turn = AngleNormalize(b[2] - a[2], -std::numbers::pi);
            return {a, b, turn, std::hypot(b[0] - a[0], b[1] - a[1])};
        }
    };

    /// Dubins paths (Dubins 1957): the shortest paths of a car that drives
    /// forward only, with a minimum turning radius. Each is three segments,
    /// Left, Straight or Right; the shortest of the six words LSL, RSR, LSR,
    /// RSL, RLR, LRL. The cost is the length driven.
    class DubinsConnector
    {
    public:
        explicit DubinsConnector(const double turning_radius = 1.0) : rho_(turning_radius) {}

        enum class Seg
        {
            kL,
            kS,
            kR
        };

        struct Path
        {
            Cfg                   start{};
            double                rho = 1;
            std::array<Seg, 3>    word{};
            std::array<double, 3> seg{kInfinity, 0, 0};  ///< segment lengths, in units of rho

            [[nodiscard]] double Length() const { return (seg[0] + seg[1] + seg[2]) * rho; }
            [[nodiscard]] Cfg    At(const double s) const
            {
                double t = std::clamp(s, 0.0, Length()) / rho;  // normalised arc length
                // Drive in a frame scaled by 1/rho, with the origin at the start.
                double x = 0, y = 0, th = start[2];
                for(int i = 0; i < 3; ++i)
                {
                    const double len = std::min(t, seg[static_cast<std::size_t>(i)]);
                    Drive(word[static_cast<std::size_t>(i)], len, x, y, th);
                    t -= len;
                    if(t <= 0)
                        break;
                }
                return {start[0] + x * rho, start[1] + y * rho, AngleNormalize(th, -std::numbers::pi)};
            }

        private:
            static void Drive(const Seg s, const double t, double& x, double& y, double& th)
            {
                switch(s)
                {
                case Seg::kL:
                    x += std::sin(th + t) - std::sin(th);
                    y += -std::cos(th + t) + std::cos(th);
                    th += t;
                    break;
                case Seg::kR:
                    x += -std::sin(th - t) + std::sin(th);
                    y += std::cos(th - t) - std::cos(th);
                    th -= t;
                    break;
                case Seg::kS:
                    x += std::cos(th) * t;
                    y += std::sin(th) * t;
                    break;
                }
            }
        };

        [[nodiscard]] double TurningRadius() const { return rho_; }

        [[nodiscard]] Path Connect(const Cfg& a, const Cfg& b) const
        {
            // Normalised problem (Shkel & Lumelsky 2001): the goal on the x axis
            // at distance d, the headings alpha and beta relative to that axis.
            const double dx = b[0] - a[0], dy = b[1] - a[1];
            const double d     = std::hypot(dx, dy) / rho_;
            const double theta = d > 0 ? Mod2Pi(std::atan2(dy, dx)) : 0;
            const double al = Mod2Pi(a[2] - theta), be = Mod2Pi(b[2] - theta);
            const double sa = std::sin(al), sb = std::sin(be), ca = std::cos(al), cb = std::cos(be);
            const double cab = std::cos(al - be), d2 = d * d;

            Path best;
            best.start = a;
            best.rho   = rho_;
            const auto offer = [&](const std::array<Seg, 3> word, const double t, const double p, const double q)
            {
                if(t + p + q < best.seg[0] + best.seg[1] + best.seg[2])
                {
                    best.word = word;
                    best.seg  = {t, p, q};
                }
            };
            using enum Seg;
            // A single arc (often: the start of another Dubins path, cut short
            // by RRT*). The words below find it only through atan2(0, 0).
            for(const Seg turn : {kL, kR})
            {
                Path arc;
                arc.start = a;
                arc.rho   = rho_;
                arc.word  = {turn, kS, turn};
                arc.seg   = {Mod2Pi(turn == kL ? b[2] - a[2] : a[2] - b[2]), 0, 0};
                const Cfg end = arc.At(arc.Length());
                if(std::hypot(end[0] - b[0], end[1] - b[1]) < 1e-7 * std::max(1.0, rho_))
                    offer(arc.word, arc.seg[0], 0, 0);
            }
            if(const double p2 = 2 + d2 - 2 * cab + 2 * d * (sa - sb); p2 >= -kTol)  // LSL
            {
                const double t1 = std::atan2(cb - ca, d + sa - sb);
                offer({kL, kS, kL}, Mod2Pi(t1 - al), Sqrt(p2), Mod2Pi(be - t1));
            }
            if(const double p2 = 2 + d2 - 2 * cab + 2 * d * (sb - sa); p2 >= -kTol)  // RSR
            {
                const double t1 = std::atan2(ca - cb, d - sa + sb);
                offer({kR, kS, kR}, Mod2Pi(al - t1), Sqrt(p2), Mod2Pi(t1 - be));
            }
            if(const double p2 = -2 + d2 + 2 * cab + 2 * d * (sa + sb); p2 >= -kTol)  // LSR
            {
                const double p  = Sqrt(p2);
                const double t0 = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2.0, p);
                offer({kL, kS, kR}, Mod2Pi(t0 - al), p, Mod2Pi(t0 - be));
            }
            if(const double p2 = -2 + d2 + 2 * cab - 2 * d * (sa + sb); p2 >= -kTol)  // RSL
            {
                const double p  = Sqrt(p2);
                const double t0 = std::atan2(ca + cb, d - sa - sb) - std::atan2(2.0, p);
                offer({kR, kS, kL}, Mod2Pi(al - t0), p, Mod2Pi(be - t0));
            }
            if(const double c = (6 - d2 + 2 * cab + 2 * d * (sa - sb)) / 8; std::abs(c) <= 1 + kTol)  // RLR
            {
                const double p = Mod2Pi(2 * std::numbers::pi - std::acos(std::clamp(c, -1.0, 1.0)));
                const double t = Mod2Pi(al - std::atan2(ca - cb, d - sa + sb) + p / 2);
                offer({kR, kL, kR}, t, p, Mod2Pi(al - be - t + p));
            }
            if(const double c = (6 - d2 + 2 * cab + 2 * d * (sb - sa)) / 8; std::abs(c) <= 1 + kTol)  // LRL
            {
                const double p = Mod2Pi(2 * std::numbers::pi - std::acos(std::clamp(c, -1.0, 1.0)));
                const double t = Mod2Pi(-al - std::atan2(ca - cb, d + sa - sb) + p / 2);
                offer({kL, kR, kL}, t, p, Mod2Pi(be - al - t + p));
            }
            return best;
        }

    private:
        // Rounding puts a segment that should be 0 a little below 0, or a word
        // whose p^2 should be 0 a little below 0. Without a tolerance the first
        // becomes a full circle (2 pi) and the second is dropped, and RRT*,
        // which reconnects to points cut from Dubins paths, gets a loop.
        static constexpr double kTol = 1e-9;

        /// Into [0, 2pi); within kTol of 2pi is 0.
        static double Mod2Pi(const double a)
        {
            const double r = AngleNormalize(a, 0);
            return r >= 2 * std::numbers::pi - kTol ? 0 : r;
        }
        static double Sqrt(const double x) { return std::sqrt(std::max(0.0, x)); }

        double rho_;
    };

    static_assert(Connector<StraightLineConnector>);
    static_assert(Connector<DubinsConnector>);
}
