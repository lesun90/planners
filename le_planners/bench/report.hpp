#pragma once
// Benchmark output: one CSV row per run, and a summary per (scene, planner)
// as CSV and as a ranked Markdown table.

#include "le_planners/bench/plan.hpp"
#include "le_planners/bench/runner.hpp"
#include "le_planners/bench/stats.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace le_planners::bench
{
    struct RunRow
    {
        RunSpec    spec;
        RunOutcome outcome;
    };

    struct SummaryRow
    {
        std::string scene;    ///< a scene label, or "all" (every scene pooled)
        std::string planner;
        Summary     summary;
        int         rank = 0;  ///< within the scene: 1 = best
    };

    /// runs.csv: planner, scene, seed, status, times, iterations, path, memory,
    /// fingerprint, the replay config, then one column per metric (all metrics
    /// that any run reported, sorted by name).
    void WriteRunsCsv(const std::vector<RunRow>& rows, const std::filesystem::path& path);

    /// traces.csv: planner, scene, seed, seconds, iteration, cost: every
    /// point of every run's best cost over time (RunResult.cost_trace).
    void WriteTracesCsv(const std::vector<RunRow>& rows, const std::filesystem::path& path);

    /// Markdown: per scene, the median best cost of each planner at 10%, 25%,
    /// 50% and 100% of the time limit. Empty unless a planner improves its
    /// solution over time (an anytime planner such as rrt_star).
    [[nodiscard]] std::string CostOverTimeMarkdown(const BenchPlan& plan, const std::vector<RunRow>& rows);

    /// Per scene in bench order (plus "all" when there are several scenes),
    /// planners ranked by success rate, then median time, then mean solved time.
    [[nodiscard]] std::vector<SummaryRow> Summarize(const BenchPlan& plan, const std::vector<RunRow>& rows);

    void WriteSummaryCsv(const std::vector<SummaryRow>& summary, const std::filesystem::path& path);

    /// Markdown report (also printed by le_bench).
    [[nodiscard]] std::string SummaryMarkdown(const BenchPlan& plan, const std::vector<SummaryRow>& summary,
                                              std::size_t completed_runs);
}
