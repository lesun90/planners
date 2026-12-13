#pragma once
// Summary statistics for benchmark runs. Standard library only.
//
// Failed runs are not dropped: a planner that fails often would otherwise look
// fast. Every run that did not solve counts at the time limit (it is
// right-censored: "took at least the limit"), so the median and quartiles are
// taken over all runs. A quantile that lands on a censored run is reported as
// "> limit".

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace le_planners::bench
{
    /// Quantile q in [0, 1] of sorted values, linear interpolation between
    /// order statistics (R type 7, NumPy's default). NaN if empty.
    [[nodiscard]] inline double Quantile(const std::vector<double>& sorted, const double q)
    {
        if(sorted.empty())
            return std::numeric_limits<double>::quiet_NaN();
        const double      pos  = std::clamp(q, 0.0, 1.0) * static_cast<double>(sorted.size() - 1);
        const std::size_t lo   = static_cast<std::size_t>(std::floor(pos));
        const std::size_t hi   = std::min(lo + 1, sorted.size() - 1);
        const double      frac = pos - static_cast<double>(lo);
        return sorted[lo] + frac * (sorted[hi] - sorted[lo]);
    }

    /// One run, as the statistics need it.
    struct RunSample
    {
        bool   solved      = false;
        bool   error       = false;  ///< crashed, killed, or exited with an error
        double seconds     = 0;      ///< planner wall time to the first solution (all of it if not solved)
        double path_length = 0;      ///< meaningful when solved
        double iterations  = 0;
        double max_rss_mb  = 0;
    };

    /// A quantile of the run times, and whether it is censored (> limit).
    struct TimeQuantile
    {
        double value    = 0;
        bool   censored = false;
    };

    struct Summary
    {
        int          runs         = 0;
        int          solved       = 0;
        int          errors       = 0;
        double       success_rate = 0;  ///< solved / runs
        TimeQuantile time_q25, time_median, time_q75;  ///< over all runs, failures at the limit
        double       solved_time_mean   = std::numeric_limits<double>::quiet_NaN();
        double       path_length_mean   = std::numeric_limits<double>::quiet_NaN();  ///< solved runs
        double       iterations_median  = std::numeric_limits<double>::quiet_NaN();
        double       max_rss_mb_max     = 0;
    };

    /// One point of a run's best cost over time (RunResult.cost_trace).
    struct CostSample
    {
        double seconds = 0;
        double cost    = 0;
    };

    /// The best cost of a run at time `t`: its last point at or before `t`;
    /// infinity if it had no solution yet. `trace` is in time order.
    [[nodiscard]] inline double CostAt(const std::vector<CostSample>& trace, const double t)
    {
        double best = std::numeric_limits<double>::infinity();
        for(const auto& p : trace)
        {
            if(p.seconds > t)
                break;
            best = std::min(best, p.cost);
        }
        return best;
    }

    /// The median of costs where infinity means "no solution": it stays
    /// infinite until more than half of the runs have one. (Quantile would
    /// interpolate inf - inf.)
    [[nodiscard]] inline double MedianCost(std::vector<double> costs)
    {
        if(costs.empty())
            return std::numeric_limits<double>::quiet_NaN();
        std::sort(costs.begin(), costs.end());
        const std::size_t n = costs.size();
        if(n % 2 == 1)
            return costs[n / 2];
        const double a = costs[n / 2 - 1], b = costs[n / 2];
        return std::isinf(b) ? b : (a + b) / 2;
    }

    /// Summarises runs. `time_limit` is the per-run limit in seconds, or
    /// infinity when the runs were limited by iterations only; then a failed
    /// run counts with its own time and nothing is censored.
    [[nodiscard]] inline Summary Summarize(const std::vector<RunSample>& runs, const double time_limit)
    {
        Summary s;
        s.runs = static_cast<int>(runs.size());
        if(runs.empty())
            return s;

        const bool          limited = std::isfinite(time_limit);
        std::vector<double> times, iters;
        double              solved_time = 0, length = 0;
        for(const auto& r : runs)
        {
            s.errors += r.error ? 1 : 0;
            s.max_rss_mb_max = std::max(s.max_rss_mb_max, r.max_rss_mb);
            iters.push_back(r.iterations);
            if(r.solved)
            {
                ++s.solved;
                solved_time += r.seconds;
                length += r.path_length;
                times.push_back(r.seconds);
            }
            else
                times.push_back(limited ? time_limit : r.seconds);
        }
        s.success_rate = static_cast<double>(s.solved) / static_cast<double>(s.runs);
        if(s.solved > 0)
        {
            s.solved_time_mean = solved_time / s.solved;
            s.path_length_mean = length / s.solved;
        }

        std::sort(times.begin(), times.end());
        std::sort(iters.begin(), iters.end());
        // A quantile is censored when it reaches into the failed runs, which all
        // sit at the top of the sorted list (at the limit).
        const auto quantile = [&](const double q)
        {
            const double pos      = q * static_cast<double>(times.size() - 1);
            const bool   censored = limited && s.solved < s.runs && std::ceil(pos) >= static_cast<double>(s.solved);
            return TimeQuantile{Quantile(times, q), censored};
        };
        s.time_q25          = quantile(0.25);
        s.time_median       = quantile(0.5);
        s.time_q75          = quantile(0.75);
        s.iterations_median = Quantile(iters, 0.5);
        return s;
    }
}
