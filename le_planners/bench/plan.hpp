#pragma once
// Expands a BenchConfig (planners x scenes x seeds) into individual runs, and
// writes one merged RunConfig per (planner, scene) for le_demo to execute.

#include "le_planners/io/paths.hpp"
#include "le_planners/proto/bench.pb.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace le_planners::bench
{
    /// One planner run.
    struct RunSpec
    {
        std::string   planner;      ///< BenchPlanner.label
        std::string   scene;        ///< BenchScene.label, or "default" (the planner config's scene)
        std::uint64_t seed = 1;
        std::string   config_path;  ///< merged RunConfig, absolute
        std::string   id;           ///< "<planner>__<scene>__s<seed>", unique, file-name safe
    };

    struct BenchPlan
    {
        config::BenchConfig        bench;
        std::vector<std::string>   planners;  ///< labels, in bench order
        std::vector<std::string>   scenes;    ///< labels, in bench order
        std::vector<RunSpec>       runs;
        double                     time_limit;     ///< seconds; infinity if iteration-limited only
        double                     kill_after;     ///< seconds; infinity: never kill
        bool                       deterministic = false;
        std::filesystem::path      out_dir;
    };

    /// Reads and validates a benchmark file. Throws ConfigError.
    [[nodiscard]] config::BenchConfig LoadBenchConfig(const std::string& path);

    /// Builds the run list and writes <out_dir>/configs/<planner>__<scene>.textproto.
    ///
    /// Run order interleaves the planners: for each seed, for each scene, every
    /// planner once. An interrupted benchmark then has comparable data for all
    /// planners, and slow drift of the machine (thermal throttling, background
    /// load) affects every planner alike.
    ///
    /// `only_planners` (labels) restricts the planners; `seed_count` > 0
    /// overrides the number of seeds.
    [[nodiscard]] BenchPlan MakePlan(const config::BenchConfig& bench, const io::PathResolver& paths,
                                     const std::filesystem::path& out_dir,
                                     const std::vector<std::string>& only_planners = {}, int seed_count = 0);
}
