#pragma once
// Runs benchmark runs as separate le_demo processes.
//
// One process per run: a crash or hang loses only that run, every run starts
// from a clean process (no warm caches or leftover state from the previous
// planner), and peak memory can be measured per run.

#include "le_planners/bench/plan.hpp"
#include "le_planners/proto/result.pb.h"

#include <atomic>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace le_planners::bench
{
    /// How one run ended.
    struct RunOutcome
    {
        std::optional<config::RunResult> result;  ///< absent if the process died or errored
        int         exit_code       = -1;         ///< 0 solved, 2 not solved, 1 error (le_demo)
        int         signal          = 0;          ///< terminating signal, if any
        bool        killed          = false;      ///< killed by the watchdog (exceeded the limit + grace)
        double      process_seconds = 0;          ///< whole process: loading, roadmap, planning
        double      max_rss_mb      = 0;          ///< peak resident memory
        std::string log_path;                     ///< le_demo's stdout + stderr

        /// "solved", "not_solved", ... from the result, else "killed" / "crashed" / "error".
        [[nodiscard]] std::string Status() const;
        [[nodiscard]] bool        Solved() const { return result && result->status() == "solved"; }
        [[nodiscard]] bool        IsError() const { return !result; }
    };

    struct RunnerOptions
    {
        std::string                                      le_demo;  ///< executable path (or a name on $PATH)
        std::vector<std::pair<std::string, std::string>> env;       ///< extra environment (runfiles)
        int                                              jobs = 1;  ///< runs in parallel
    };

    /// Runs every spec of the plan. `on_done(index, outcome)` is called as each
    /// run finishes (completion order). Stops launching new runs once `stop`
    /// is set; runs already started finish (Ctrl-C also reaches them, and
    /// le_demo stops cleanly).
    void RunAll(const BenchPlan& plan, const RunnerOptions& opt, const std::atomic<bool>& stop,
                const std::function<void(std::size_t, const RunOutcome&)>& on_done);
}
