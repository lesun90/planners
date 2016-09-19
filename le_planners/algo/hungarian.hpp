#pragma once
// Optimal linear assignment (Hungarian / Kuhn-Munkres), O(n^2 m).
// Standard library only. An empty cost matrix gives an empty assignment.

#include <limits>
#include <vector>

namespace le_planners::algo
{
    struct AssignmentResult
    {
        /// assignment[row] = column, or -1 when the row is unassigned
        /// (only possible when there are more rows than columns).
        std::vector<int> assignment;
        double           cost = 0;
    };

    /// Minimum-cost assignment for a rows x cols cost matrix (rows may differ from cols).
    [[nodiscard]] inline AssignmentResult SolveAssignment(const std::vector<std::vector<double>>& cost)
    {
        AssignmentResult res;
        const int rows = static_cast<int>(cost.size());
        res.assignment.assign(static_cast<std::size_t>(rows), -1);
        if(rows == 0)
            return res;
        const int cols = static_cast<int>(cost[0].size());
        if(cols == 0)
            return res;

        // The core routine needs n <= m; transpose otherwise.
        const bool transposed = rows > cols;
        const int  n          = transposed ? cols : rows;
        const int  m          = transposed ? rows : cols;
        auto       a          = [&](const int i, const int j)  // 1-based
        {
            return transposed ? cost[static_cast<std::size_t>(j - 1)][static_cast<std::size_t>(i - 1)]
                              : cost[static_cast<std::size_t>(i - 1)][static_cast<std::size_t>(j - 1)];
        };

        constexpr double kInf = std::numeric_limits<double>::infinity();
        std::vector<double> u(static_cast<std::size_t>(n + 1), 0.0), v(static_cast<std::size_t>(m + 1), 0.0);
        std::vector<int>    p(static_cast<std::size_t>(m + 1), 0), way(static_cast<std::size_t>(m + 1), 0);
        for(int i = 1; i <= n; ++i)
        {
            p[0]   = i;
            int j0 = 0;
            std::vector<double> minv(static_cast<std::size_t>(m + 1), kInf);
            std::vector<bool>   used(static_cast<std::size_t>(m + 1), false);
            do
            {
                used[static_cast<std::size_t>(j0)] = true;
                const int i0    = p[static_cast<std::size_t>(j0)];
                double    delta = kInf;
                int       j1    = 0;
                for(int j = 1; j <= m; ++j)
                {
                    if(used[static_cast<std::size_t>(j)])
                        continue;
                    const double cur = a(i0, j) - u[static_cast<std::size_t>(i0)] - v[static_cast<std::size_t>(j)];
                    if(cur < minv[static_cast<std::size_t>(j)])
                    {
                        minv[static_cast<std::size_t>(j)] = cur;
                        way[static_cast<std::size_t>(j)]  = j0;
                    }
                    if(minv[static_cast<std::size_t>(j)] < delta)
                    {
                        delta = minv[static_cast<std::size_t>(j)];
                        j1    = j;
                    }
                }
                for(int j = 0; j <= m; ++j)
                {
                    if(used[static_cast<std::size_t>(j)])
                    {
                        u[static_cast<std::size_t>(p[static_cast<std::size_t>(j)])] += delta;
                        v[static_cast<std::size_t>(j)] -= delta;
                    }
                    else
                        minv[static_cast<std::size_t>(j)] -= delta;
                }
                j0 = j1;
            } while(p[static_cast<std::size_t>(j0)] != 0);
            do
            {
                const int j1                         = way[static_cast<std::size_t>(j0)];
                p[static_cast<std::size_t>(j0)]      = p[static_cast<std::size_t>(j1)];
                j0                                   = j1;
            } while(j0 != 0);
        }

        for(int j = 1; j <= m; ++j)
        {
            const int i = p[static_cast<std::size_t>(j)];
            if(i == 0)
                continue;
            const int row = transposed ? j - 1 : i - 1;
            const int col = transposed ? i - 1 : j - 1;
            res.assignment[static_cast<std::size_t>(row)] = col;
            res.cost += cost[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)];
        }
        return res;
    }
}
