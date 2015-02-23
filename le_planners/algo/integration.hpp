#pragma once
// RK4 integration and constant-acceleration time step.
// Standard library only.

#include "le_planners/algo/types.hpp"

#include <cmath>
#include <span>
#include <vector>

namespace le_planners::algo
{
    // Classic RK4 step.
    // f(s, t, ds) must write the time derivative of s into ds.
    template <typename DerivFn>
    void Rk4Step(std::span<const double> s, const double dt, DerivFn&& f, std::span<double> snew)
    {
        const std::size_t n      = s.size();
        const double      hhalf  = 0.5 * dt;
        const double      hthird = dt / 3.0;
        const double      hsixth = dt / 6.0;
        std::vector<double> wa(n), wb(n);

        f(s, 0.0, std::span<double>(wa));
        for(std::size_t i = 0; i < n; ++i)
        {
            snew[i] = s[i] + hsixth * wa[i];
            wa[i]   = s[i] + hhalf * wa[i];
        }
        f(std::span<const double>(wa), hhalf, std::span<double>(wb));
        for(std::size_t i = 0; i < n; ++i)
        {
            snew[i] += hthird * wb[i];
            wb[i] = s[i] + hhalf * wb[i];
        }
        f(std::span<const double>(wb), hhalf, std::span<double>(wa));
        for(std::size_t i = 0; i < n; ++i)
        {
            snew[i] += hthird * wa[i];
            wa[i] = s[i] + dt * wa[i];
        }
        f(std::span<const double>(wa), dt, std::span<double>(wb));
        for(std::size_t i = 0; i < n; ++i)
            snew[i] += hsixth * wb[i];
    }

    /// Time to travel distance d from velocity v with constant acceleration a
    /// (`fallback` is the value returned
    /// when no branch applies: EPSILON for the car models, 0 for the snake).
    [[nodiscard]] inline double TimeStepConstantAcceleration(const double v, const double a, const double d,
                                                             const double fallback = kEpsilon)
    {
        if(std::fabs(a) < kEpsilon)
        {
            const double absv = std::fabs(v);
            return absv < kEpsilon ? (d / kEpsilon) : (d / absv);
        }
        if(a >= 0.0 && v >= 0.0)
            return std::fabs((-v + std::sqrt(v * v + 2 * a * d)) / a);
        if(a <= 0.0 && v <= 0.0)
            return std::fabs((v + std::sqrt(std::fabs(v * v - 2 * a * d))) / (-a));
        if(a <= 0.0 && v >= 0.0)
        {
            const double b2_4ac = v * v + 2 * a * d;
            if(b2_4ac >= 0.0)
                return std::fabs((-v + std::sqrt(b2_4ac)) / a);
            const double dist_remaining = d - v * v / (2 * a);
            return std::sqrt(2 * dist_remaining / std::fabs(a));
        }
        if(a >= 0 && v <= 0.0)
        {
            const double b2_4ac = v * v - 2 * a * d;
            if(b2_4ac >= 0.0)
                return std::fabs((-v - std::sqrt(b2_4ac)) / a);
            const double dist_remaining = d + v * v / (2 * a);
            return std::sqrt(2 * dist_remaining / a);
        }
        return fallback;
    }
}
