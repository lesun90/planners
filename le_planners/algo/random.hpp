#pragma once
// Random-number helpers shared by every algorithm.
//
// Only depends on the standard library. All algorithms take the generator by
// reference, so callers control seeding and reproducibility; there is no
// global RNG.
//
// Portable: std::generate_canonical, std::uniform_*_distribution and
// std::shuffle are implementation-defined, so libstdc++ and libc++ give
// different numbers from the same seed. The helpers below use fixed formulas
// instead, so a seed gives the same run on every standard library
// Use these helpers, not the std distributions, in algorithms.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <random>
#include <span>
#include <vector>

namespace le_planners::algo
{
    /// Default generator used by the framework. Any type modelling
    /// std::uniform_random_bit_generator works with the helpers below.
    using Rng = std::mt19937_64;

    /// Uniform double in [0, 1) with 53 random bits. Portable for 64-bit and
    /// 32-bit full-range generators (std::mt19937_64, std::mt19937, ...).
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] double UniformReal(G& g)
    {
        using R = typename G::result_type;
        if constexpr(G::min() == 0 && G::max() == std::numeric_limits<std::uint64_t>::max())
            return static_cast<double>(static_cast<std::uint64_t>(g()) >> 11) * 0x1.0p-53;
        else if constexpr(G::min() == 0 && G::max() == std::numeric_limits<std::uint32_t>::max())
        {
            // MT19937 reference genrand_res53.
            const auto a = static_cast<std::uint32_t>(g()) >> 5;
            const auto b = static_cast<std::uint32_t>(g()) >> 6;
            return (a * 67108864.0 + b) * 0x1.0p-53;
        }
        else
        {
            static_assert(sizeof(R) > 0);
            return std::generate_canonical<double, 53>(g);  // other generators: not portable
        }
    }

    /// Uniform double in [lo, hi).
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] double UniformReal(G& g, const double lo, const double hi)
    {
        return lo + (hi - lo) * UniformReal(g);
    }

    /// Normal double (Box-Muller, one value per two draws).
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] double Normal(G& g, const double mean, const double stddev)
    {
        const double r = std::sqrt(-2.0 * std::log(1.0 - UniformReal(g)));  // 1 - U is in (0, 1]
        return mean + stddev * r * std::cos(2.0 * std::numbers::pi * UniformReal(g));
    }

    /// Uniform integer in [lo, hi] (inclusive): lo + floor(U * (hi - lo + 1)).
    /// Arguments are reordered if lo > hi.
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] long UniformInt(G& g, long lo, long hi)
    {
        if(lo > hi)
            std::swap(lo, hi);
        const long x = lo + static_cast<long>(UniformReal(g, 0.0, static_cast<double>(hi - lo + 1)));
        return std::min(x, hi);
    }

    /// Uniform point inside a disc.
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] std::array<double, 2> SamplePointInCircle(G& g, const double cx, const double cy, const double r)
    {
        const double s     = r * std::sqrt(UniformReal(g));
        const double theta = UniformReal(g, 0.0, 2.0 * std::numbers::pi);
        return {s * std::cos(theta) + cx, s * std::sin(theta) + cy};
    }

    /// Uniform point inside a triangle.
    template <std::uniform_random_bit_generator G>
    [[nodiscard]] std::array<double, 2> SamplePointInTriangle(G& g,
                                                              const std::array<double, 2>& a,
                                                              const std::array<double, 2>& b,
                                                              const std::array<double, 2>& c)
    {
        double a1 = UniformReal(g);
        double a2 = UniformReal(g);
        if(a1 + a2 > 1.0)
        {
            a1 = 1 - a1;
            a2 = 1 - a2;
        }
        return {a[0] + a1 * (b[0] - a[0]) + a2 * (c[0] - a[0]),
                a[1] + a1 * (b[1] - a[1]) + a2 * (c[1] - a[1])};
    }

    /// In-place random permutation:
    /// for i in [0, n): swap(items[i], items[UniformInt(i, n-1)]).
    template <typename T, std::uniform_random_bit_generator G>
    void Permute(G& g, std::vector<T>& items)
    {
        const long n = static_cast<long>(items.size());
        for(long i = 0; i < n; ++i)
            std::swap(items[static_cast<std::size_t>(i)],
                      items[static_cast<std::size_t>(UniformInt(g, i, n - 1))]);
    }

    /// Fisher-Yates shuffle (replaces the removed std::random_shuffle). Unlike
    /// std::shuffle, the result is the same on every standard library.
    template <typename T, std::uniform_random_bit_generator G>
    void Shuffle(G& g, std::vector<T>& items)
    {
        for(long i = static_cast<long>(items.size()) - 1; i > 0; --i)
            std::swap(items[static_cast<std::size_t>(i)], items[static_cast<std::size_t>(UniformInt(g, 0, i))]);
    }
}
