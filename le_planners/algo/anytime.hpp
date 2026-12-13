#pragma once
// The best solution cost of an anytime planner over a run (RRT*, ...): one
// point each time it improves. Standard library only.
//
// le_demo writes it to the run's result (RunResult.cost_trace), le_bench
// collects it (traces.csv), and scripts/plot_bench.py draws best cost over
// time from it.

#include "le_planners/algo/types.hpp"

#include <vector>

namespace le_planners::algo
{
    struct CostPoint
    {
        double seconds   = 0;  ///< since the run started (pauses left out)
        long   iteration = 0;
        double cost      = kInfinity;
    };

    class CostTrace
    {
    public:
        /// Records `cost` if it is lower than the best so far (by more than
        /// `min_gain`, so that rounding noise is not a new point). Returns true
        /// if it was recorded.
        bool Improve(const double seconds, const long iteration, const double cost, const double min_gain = 1e-9)
        {
            if(!(cost < Best() - min_gain))
                return false;
            points_.push_back({seconds, iteration, cost});
            return true;
        }

        [[nodiscard]] double Best() const { return points_.empty() ? kInfinity : points_.back().cost; }
        [[nodiscard]] bool   Empty() const { return points_.empty(); }
        [[nodiscard]] const std::vector<CostPoint>& Points() const { return points_; }

    private:
        std::vector<CostPoint> points_;
    };
}
