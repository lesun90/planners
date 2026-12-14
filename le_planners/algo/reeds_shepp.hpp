#pragma once
// Reeds-Shepp paths (Reeds and Shepp 1990): the shortest paths of a car that
// drives forward and backward, with a minimum turning radius. A Connector
// (connector.hpp), next to Dubins, which drives forward only. Standard library
// only.
//
// A path is up to five segments, each a Left or Right arc or a Straight, each
// driven forward or backward. The shortest of the 48 words is found by trying
// 18 base words and their time-flip (drive it backward) and reflection
// (swap left and right) symmetries: the formulas of section 8 of the paper,
// in the form of OMPL's ReedsSheppStateSpace.
//
// The cost is the length driven, forward and backward alike. Gear(s) says
// which way the car drives at arc length s; Cusps() counts the switches.

#include "le_planners/algo/connector.hpp"
#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace le_planners::algo
{
    class ReedsSheppConnector
    {
    public:
        explicit ReedsSheppConnector(const double turning_radius = 1.0) : rho_(turning_radius) {}

        enum class Seg
        {
            kNop,
            kL,
            kS,
            kR
        };

        struct Path
        {
            Cfg                   start{};
            double                rho = 1;
            std::array<Seg, 5>    word{};
            std::array<double, 5> seg{};  ///< signed segment lengths, in units of rho: < 0 is backward
            double                total = kInfinity;  ///< sum of |seg|, in units of rho

            [[nodiscard]] double Length() const { return total * rho; }

            /// The configuration at arc length s in [0, Length()].
            [[nodiscard]] Cfg At(const double s) const
            {
                double t = std::clamp(s, 0.0, Length()) / rho;
                double x = 0, y = 0, th = start[2];
                for(std::size_t i = 0; i < 5 && word[i] != Seg::kNop; ++i)
                {
                    const double len = std::min(t, std::abs(seg[i]));
                    Drive(word[i], seg[i] < 0 ? -len : len, x, y, th);
                    t -= len;
                    if(t <= 0)
                        break;
                }
                return {start[0] + x * rho, start[1] + y * rho, AngleNormalize(th, -std::numbers::pi)};
            }

            /// +1 if the car drives forward at arc length s, -1 if backward.
            [[nodiscard]] int Gear(const double s) const
            {
                double t = std::clamp(s, 0.0, Length()) / rho;
                int    g = 1;
                for(std::size_t i = 0; i < 5 && word[i] != Seg::kNop; ++i)
                {
                    if(std::abs(seg[i]) < 1e-9)
                        continue;
                    g = seg[i] < 0 ? -1 : 1;
                    if(t <= std::abs(seg[i]))
                        return g;
                    t -= std::abs(seg[i]);
                }
                return g;
            }

            /// The number of direction switches (cusps) along the path.
            [[nodiscard]] int Cusps() const
            {
                int n = 0, g = 0;
                for(std::size_t i = 0; i < 5 && word[i] != Seg::kNop; ++i)
                {
                    if(std::abs(seg[i]) < 1e-9)
                        continue;
                    const int gi = seg[i] < 0 ? -1 : 1;
                    n += g != 0 && gi != g;
                    g = gi;
                }
                return n;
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
                case Seg::kNop:
                    break;
                }
            }
        };

        [[nodiscard]] double TurningRadius() const { return rho_; }

        [[nodiscard]] Path Connect(const Cfg& a, const Cfg& b) const
        {
            Best best;
            best.p.start = a;
            best.p.rho   = rho_;
            Words(a, b, best);
            return best.p;
        }

        /// Every word that joins a to b (up to 48), in no order: the shortest
        /// is Connect's. A planner whose cost is not the length (Hybrid A*:
        /// gear switches cost extra) picks among them.
        [[nodiscard]] std::vector<Path> ConnectAll(const Cfg& a, const Cfg& b) const
        {
            All all{a, rho_, {}};
            Words(a, b, all);
            return std::move(all.paths);
        }

    private:
        /// Where the words go: the shortest kept, or all of them.
        struct Best
        {
            Path p;
        };
        struct All
        {
            Cfg               start;
            double            rho;
            std::vector<Path> paths;
        };

        template <typename Out>
        void Words(const Cfg& a, const Cfg& b, Out& out) const
        {
            // The goal in the frame of the start, scaled by 1/rho.
            const double dx = b[0] - a[0], dy = b[1] - a[1], c = std::cos(a[2]), s = std::sin(a[2]);
            const double x = (c * dx + s * dy) / rho_, y = (-s * dx + c * dy) / rho_, phi = b[2] - a[2];
            Csc(x, y, phi, out);
            Ccc(x, y, phi, out);
            Cccc(x, y, phi, out);
            Ccsc(x, y, phi, out);
            Ccscc(x, y, phi, out);
        }

        static constexpr double kPi   = std::numbers::pi;
        static constexpr double kZero = 1e-9;  // tolerance of the sign tests, as in OMPL (10 * eps)

        using Word = std::array<Seg, 5>;
        static constexpr std::array<Word, 18> kWords = {{
            {Seg::kL, Seg::kR, Seg::kL, Seg::kNop, Seg::kNop},  // 0
            {Seg::kR, Seg::kL, Seg::kR, Seg::kNop, Seg::kNop},  // 1
            {Seg::kL, Seg::kR, Seg::kL, Seg::kR, Seg::kNop},    // 2
            {Seg::kR, Seg::kL, Seg::kR, Seg::kL, Seg::kNop},    // 3
            {Seg::kL, Seg::kR, Seg::kS, Seg::kL, Seg::kNop},    // 4
            {Seg::kR, Seg::kL, Seg::kS, Seg::kR, Seg::kNop},    // 5
            {Seg::kL, Seg::kS, Seg::kR, Seg::kL, Seg::kNop},    // 6
            {Seg::kR, Seg::kS, Seg::kL, Seg::kR, Seg::kNop},    // 7
            {Seg::kL, Seg::kR, Seg::kS, Seg::kR, Seg::kNop},    // 8
            {Seg::kR, Seg::kL, Seg::kS, Seg::kL, Seg::kNop},    // 9
            {Seg::kR, Seg::kS, Seg::kR, Seg::kL, Seg::kNop},    // 10
            {Seg::kL, Seg::kS, Seg::kL, Seg::kR, Seg::kNop},    // 11
            {Seg::kL, Seg::kS, Seg::kR, Seg::kNop, Seg::kNop},  // 12
            {Seg::kR, Seg::kS, Seg::kL, Seg::kNop, Seg::kNop},  // 13
            {Seg::kL, Seg::kS, Seg::kL, Seg::kNop, Seg::kNop},  // 14
            {Seg::kR, Seg::kS, Seg::kR, Seg::kNop, Seg::kNop},  // 15
            {Seg::kL, Seg::kR, Seg::kS, Seg::kL, Seg::kR},      // 16
            {Seg::kR, Seg::kL, Seg::kS, Seg::kR, Seg::kL},      // 17
        }};

        /// Into [-pi, pi]. pi stays pi: the sign tests below accept a half
        /// turn forward, which -pi would turn into a backward one.
        static double Mod2Pi(const double a)
        {
            double v = std::fmod(a, 2 * kPi);
            if(v < -kPi)
                v += 2 * kPi;
            else if(v > kPi)
                v -= 2 * kPi;
            return v;
        }
        static void Polar(const double x, const double y, double& r, double& theta)
        {
            r     = std::sqrt(x * x + y * y);
            theta = std::atan2(y, x);
        }
        static void TauOmega(const double u, const double v, const double xi, const double eta, const double phi,
                             double& tau, double& omega)
        {
            const double delta = Mod2Pi(u - v), a = std::sin(u) - std::sin(delta), b = std::cos(u) - std::cos(delta) - 1;
            const double t1 = std::atan2(eta * a - xi * b, xi * a + eta * b);
            const double t2 = 2 * (std::cos(delta) - std::cos(v) - std::cos(u)) + 3;
            tau             = t2 < 0 ? Mod2Pi(t1 + kPi) : Mod2Pi(t1);
            omega           = Mod2Pi(tau - u + v - phi);
        }

        /// Keeps the word if it is shorter than the best so far.
        static void Offer(Best& best, const std::size_t word, const std::array<double, 5>& seg)
        {
            Path& p     = best.p;
            double total = 0;
            for(const double v : seg)
                total += std::abs(v);
            if(total < p.total)
            {
                p.word  = kWords[word];
                p.seg   = seg;
                p.total = total;
            }
        }
        /// Keeps every word.
        static void Offer(All& all, const std::size_t word, const std::array<double, 5>& seg)
        {
            Path p;
            p.start = all.start;
            p.rho   = all.rho;
            p.word  = kWords[word];
            p.seg   = seg;
            p.total = 0;
            for(const double v : seg)
                p.total += std::abs(v);
            all.paths.push_back(p);
        }

        // ---- 8.1 and 8.2: CSC ---------------------------------------------
        static bool LpSpLp(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            Polar(x - std::sin(phi), y - 1 + std::cos(phi), u, t);
            if(t >= -kZero)
            {
                v = Mod2Pi(phi - t);
                if(v >= -kZero)
                    return true;
            }
            return false;
        }
        static bool LpSpRp(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            double t1 = 0, u1 = 0;
            Polar(x + std::sin(phi), y - 1 - std::cos(phi), u1, t1);
            u1 = u1 * u1;
            if(u1 >= 4)
            {
                u                  = std::sqrt(u1 - 4);
                const double theta = std::atan2(2, u);
                t                  = Mod2Pi(t1 + theta);
                v                  = Mod2Pi(t - phi);
                return t >= -kZero && v >= -kZero;
            }
            return false;
        }
        template <typename Out>
        static void Csc(const double x, const double y, const double phi, Out& p)
        {
            double t = 0, u = 0, v = 0;
            if(LpSpLp(x, y, phi, t, u, v))
                Offer(p, 14, {t, u, v, 0, 0});
            if(LpSpLp(-x, y, -phi, t, u, v))  // timeflip
                Offer(p, 14, {-t, -u, -v, 0, 0});
            if(LpSpLp(x, -y, -phi, t, u, v))  // reflect
                Offer(p, 15, {t, u, v, 0, 0});
            if(LpSpLp(-x, -y, phi, t, u, v))  // timeflip + reflect
                Offer(p, 15, {-t, -u, -v, 0, 0});
            if(LpSpRp(x, y, phi, t, u, v))
                Offer(p, 12, {t, u, v, 0, 0});
            if(LpSpRp(-x, y, -phi, t, u, v))
                Offer(p, 12, {-t, -u, -v, 0, 0});
            if(LpSpRp(x, -y, -phi, t, u, v))
                Offer(p, 13, {t, u, v, 0, 0});
            if(LpSpRp(-x, -y, phi, t, u, v))
                Offer(p, 13, {-t, -u, -v, 0, 0});
        }

        // ---- 8.3 and 8.4: CCC ---------------------------------------------
        static bool LpRmL(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            const double xi = x - std::sin(phi), eta = y - 1 + std::cos(phi);
            double       u1 = 0, theta = 0;
            Polar(xi, eta, u1, theta);
            if(u1 <= 4)
            {
                u = -2 * std::asin(0.25 * u1);
                t = Mod2Pi(theta + 0.5 * u + kPi);
                v = Mod2Pi(phi - t + u);
                return t >= -kZero && u <= kZero;
            }
            return false;
        }
        template <typename Out>
        static void Ccc(const double x, const double y, const double phi, Out& p)
        {
            double t = 0, u = 0, v = 0;
            if(LpRmL(x, y, phi, t, u, v))
                Offer(p, 0, {t, u, v, 0, 0});
            if(LpRmL(-x, y, -phi, t, u, v))
                Offer(p, 0, {-t, -u, -v, 0, 0});
            if(LpRmL(x, -y, -phi, t, u, v))
                Offer(p, 1, {t, u, v, 0, 0});
            if(LpRmL(-x, -y, phi, t, u, v))
                Offer(p, 1, {-t, -u, -v, 0, 0});
            // backwards: the same words, driven from the goal
            const double xb = x * std::cos(phi) + y * std::sin(phi), yb = x * std::sin(phi) - y * std::cos(phi);
            if(LpRmL(xb, yb, phi, t, u, v))
                Offer(p, 0, {v, u, t, 0, 0});
            if(LpRmL(-xb, yb, -phi, t, u, v))
                Offer(p, 0, {-v, -u, -t, 0, 0});
            if(LpRmL(xb, -yb, -phi, t, u, v))
                Offer(p, 1, {v, u, t, 0, 0});
            if(LpRmL(-xb, -yb, phi, t, u, v))
                Offer(p, 1, {-v, -u, -t, 0, 0});
        }

        // ---- 8.7 and 8.8: CCCC --------------------------------------------
        static bool LpRupLumRm(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            const double xi = x + std::sin(phi), eta = y - 1 - std::cos(phi);
            const double rho = 0.25 * (2 + std::sqrt(xi * xi + eta * eta));
            if(rho <= 1)
            {
                u = std::acos(rho);
                TauOmega(u, -u, xi, eta, phi, t, v);
                return t >= -kZero && v <= kZero;
            }
            return false;
        }
        static bool LpRumLumRp(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            const double xi = x + std::sin(phi), eta = y - 1 - std::cos(phi);
            const double rho = (20 - xi * xi - eta * eta) / 16;
            if(rho >= 0 && rho <= 1)
            {
                u = -std::acos(rho);
                if(u >= -0.5 * kPi)
                {
                    TauOmega(u, u, xi, eta, phi, t, v);
                    return t >= -kZero && v >= -kZero;
                }
            }
            return false;
        }
        template <typename Out>
        static void Cccc(const double x, const double y, const double phi, Out& p)
        {
            double t = 0, u = 0, v = 0;
            if(LpRupLumRm(x, y, phi, t, u, v))
                Offer(p, 2, {t, u, -u, v, 0});
            if(LpRupLumRm(-x, y, -phi, t, u, v))
                Offer(p, 2, {-t, -u, u, -v, 0});
            if(LpRupLumRm(x, -y, -phi, t, u, v))
                Offer(p, 3, {t, u, -u, v, 0});
            if(LpRupLumRm(-x, -y, phi, t, u, v))
                Offer(p, 3, {-t, -u, u, -v, 0});
            if(LpRumLumRp(x, y, phi, t, u, v))
                Offer(p, 2, {t, u, u, v, 0});
            if(LpRumLumRp(-x, y, -phi, t, u, v))
                Offer(p, 2, {-t, -u, -u, -v, 0});
            if(LpRumLumRp(x, -y, -phi, t, u, v))
                Offer(p, 3, {t, u, u, v, 0});
            if(LpRumLumRp(-x, -y, phi, t, u, v))
                Offer(p, 3, {-t, -u, -u, -v, 0});
        }

        // ---- 8.9 and 8.10: CCSC -------------------------------------------
        static bool LpRmSmLm(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            const double xi = x - std::sin(phi), eta = y - 1 + std::cos(phi);
            double       rho = 0, theta = 0;
            Polar(xi, eta, rho, theta);
            if(rho >= 2)
            {
                const double r = std::sqrt(rho * rho - 4);
                u              = 2 - r;
                t              = Mod2Pi(theta + std::atan2(r, -2));
                v              = Mod2Pi(phi - 0.5 * kPi - t);
                return t >= -kZero && u <= kZero && v <= kZero;
            }
            return false;
        }
        static bool LpRmSmRm(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            const double xi = x + std::sin(phi), eta = y - 1 - std::cos(phi);
            double       rho = 0, theta = 0;
            Polar(-eta, xi, rho, theta);
            if(rho >= 2)
            {
                t = theta;
                u = 2 - rho;
                v = Mod2Pi(t + 0.5 * kPi - phi);
                return t >= -kZero && u <= kZero && v <= kZero;
            }
            return false;
        }
        template <typename Out>
        static void Ccsc(const double x, const double y, const double phi, Out& p)
        {
            constexpr double h = 0.5 * kPi;
            double           t = 0, u = 0, v = 0;
            if(LpRmSmLm(x, y, phi, t, u, v))
                Offer(p, 4, {t, -h, u, v, 0});
            if(LpRmSmLm(-x, y, -phi, t, u, v))
                Offer(p, 4, {-t, h, -u, -v, 0});
            if(LpRmSmLm(x, -y, -phi, t, u, v))
                Offer(p, 5, {t, -h, u, v, 0});
            if(LpRmSmLm(-x, -y, phi, t, u, v))
                Offer(p, 5, {-t, h, -u, -v, 0});
            if(LpRmSmRm(x, y, phi, t, u, v))
                Offer(p, 8, {t, -h, u, v, 0});
            if(LpRmSmRm(-x, y, -phi, t, u, v))
                Offer(p, 8, {-t, h, -u, -v, 0});
            if(LpRmSmRm(x, -y, -phi, t, u, v))
                Offer(p, 9, {t, -h, u, v, 0});
            if(LpRmSmRm(-x, -y, phi, t, u, v))
                Offer(p, 9, {-t, h, -u, -v, 0});
            // backwards
            const double xb = x * std::cos(phi) + y * std::sin(phi), yb = x * std::sin(phi) - y * std::cos(phi);
            if(LpRmSmLm(xb, yb, phi, t, u, v))
                Offer(p, 6, {v, u, -h, t, 0});
            if(LpRmSmLm(-xb, yb, -phi, t, u, v))
                Offer(p, 6, {-v, -u, h, -t, 0});
            if(LpRmSmLm(xb, -yb, -phi, t, u, v))
                Offer(p, 7, {v, u, -h, t, 0});
            if(LpRmSmLm(-xb, -yb, phi, t, u, v))
                Offer(p, 7, {-v, -u, h, -t, 0});
            if(LpRmSmRm(xb, yb, phi, t, u, v))
                Offer(p, 10, {v, u, -h, t, 0});
            if(LpRmSmRm(-xb, yb, -phi, t, u, v))
                Offer(p, 10, {-v, -u, h, -t, 0});
            if(LpRmSmRm(xb, -yb, -phi, t, u, v))
                Offer(p, 11, {v, u, -h, t, 0});
            if(LpRmSmRm(-xb, -yb, phi, t, u, v))
                Offer(p, 11, {-v, -u, h, -t, 0});
        }

        // ---- 8.11: CCSCC --------------------------------------------------
        static bool LpRmSLmRp(const double x, const double y, const double phi, double& t, double& u, double& v)
        {
            const double xi = x + std::sin(phi), eta = y - 1 - std::cos(phi);
            double       rho = 0, theta = 0;
            Polar(xi, eta, rho, theta);
            if(rho >= 2)
            {
                u = 4 - std::sqrt(rho * rho - 4);
                if(u <= kZero)
                {
                    t = Mod2Pi(std::atan2((4 - u) * xi - 2 * eta, -2 * xi + (u - 4) * eta));
                    v = Mod2Pi(t - phi);
                    return t >= -kZero && v >= -kZero;
                }
            }
            return false;
        }
        template <typename Out>
        static void Ccscc(const double x, const double y, const double phi, Out& p)
        {
            constexpr double h = 0.5 * kPi;
            double           t = 0, u = 0, v = 0;
            if(LpRmSLmRp(x, y, phi, t, u, v))
                Offer(p, 16, {t, -h, u, -h, v});
            if(LpRmSLmRp(-x, y, -phi, t, u, v))
                Offer(p, 16, {-t, h, -u, h, -v});
            if(LpRmSLmRp(x, -y, -phi, t, u, v))
                Offer(p, 17, {t, -h, u, -h, v});
            if(LpRmSLmRp(-x, -y, phi, t, u, v))
                Offer(p, 17, {-t, h, -u, h, -v});
        }

        double rho_;
    };

    static_assert(Connector<ReedsSheppConnector>);
}
