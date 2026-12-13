// le_bench: compare planners on the same scenes and seeds.
//
//   bazel run -c opt //apps/le_bench -- --bench=benchmarks/multi_robot.conf
//   bazel run -c opt //apps/le_bench -- --bench=benchmarks/smoke.conf --planners=coop,coord --seeds=3
//
// Each run is a separate le_demo process. Results go to out/bench/<name>/:
//   runs.csv      one row per run (status, times, iterations, path, memory, fingerprint, metrics)
//   summary.csv   per scene and planner: success rate, median/quartile times, ...
//   summary.md    the same, ranked, as Markdown (also printed)
//   configs/      the merged config of every (planner, scene): replay any run with its seed
//   logs/ results/ le_demo's output and result file per run
// Plot with scripts/plot_bench.py out/bench/<name>.
#include "le_planners/bench/plan.hpp"
#include "le_planners/bench/report.hpp"
#include "le_planners/bench/runner.hpp"
#include "le_planners/core/config.hpp"
#include "le_planners/io/paths.hpp"
#include "tools/cpp/runfiles/runfiles.h"

#include <gflags/gflags.h>
#include <glog/logging.h>
#include <google/protobuf/text_format.h>

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <tuple>

DEFINE_string(bench, "", "Benchmark file (le_planners.config.BenchConfig, text format), e.g. benchmarks/multi_robot.conf");
DEFINE_string(out, "", "Output directory (default: out/bench/<name>)");
DEFINE_int32(jobs, 1, "Runs in parallel. Keep 1 for timing comparisons: parallel runs compete for CPU and memory");
DEFINE_string(planners, "", "Comma-separated planner labels to run (default: all in the benchmark)");
DEFINE_int32(seeds, 0, "Number of seeds, overriding the benchmark (default: the benchmark's)");
DEFINE_string(le_demo, "", "le_demo executable (default: found next to le_bench, in runfiles, or on $PATH)");

namespace
{
    namespace fs = std::filesystem;
    using bazel::tools::cpp::runfiles::Runfiles;

    std::atomic<bool> g_stop{false};

    std::vector<std::string> SplitComma(const std::string& s)
    {
        std::vector<std::string> out;
        std::stringstream        ss(s);
        for(std::string item; std::getline(ss, item, ',');)
            if(!item.empty())
                out.push_back(item);
        return out;
    }

    std::string FindLeDemo(const Runfiles* runfiles)
    {
        if(!FLAGS_le_demo.empty())
            return FLAGS_le_demo;
        std::error_code ec;
        if(runfiles)
            for(const char* p : {"_main/apps/le_demo/le_demo", "le_planners/apps/le_demo/le_demo"})
                if(const auto r = runfiles->Rlocation(p); !r.empty() && fs::is_regular_file(r, ec))
                    return r;
        if(const auto self = fs::read_symlink("/proc/self/exe", ec); !ec)  // Linux: installed side by side
            if(const auto sibling = self.parent_path() / "le_demo"; fs::is_regular_file(sibling, ec))
                return sibling.string();
        return "le_demo";  // $PATH (the runtime Docker image)
    }

    /// Output directory: relative paths are taken from where the user ran the
    /// command (under `bazel run`, not the runfiles tree).
    fs::path OutDir(const std::string& name)
    {
        fs::path p = FLAGS_out.empty() ? fs::path("out") / "bench" / name : fs::path(FLAGS_out);
        if(p.is_relative())
            if(const char* wd = std::getenv("BUILD_WORKING_DIRECTORY"))
                p = fs::path(wd) / p;
        return p;
    }

    /// Removes the outputs of a previous run of the same benchmark.
    void CleanOutDir(const fs::path& dir)
    {
        std::error_code ec;
        for(const char* sub : {"configs", "logs", "results"})
            fs::remove_all(dir / sub, ec);
        for(const char* f : {"runs.csv", "summary.csv", "summary.md", "bench.conf", "environment.txt"})
            fs::remove(dir / f, ec);
        fs::create_directories(dir);
    }

    std::string FirstLineWith(const std::string& file, const std::string& prefix)
    {
        std::ifstream in(file);
        for(std::string line; std::getline(in, line);)
            if(line.rfind(prefix, 0) == 0)
                return line.substr(line.find(':') + 1);
        return "";
    }

    /// Records the machine, so results from different machines are not mixed up.
    void WriteEnvironment(const fs::path& dir, const std::string& le_demo)
    {
        std::ofstream out(dir / "environment.txt");
        char          host[256] = {};
        ::gethostname(host, sizeof host - 1);
        const std::time_t now = std::time(nullptr);
        char              when[64];
        std::strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S", std::localtime(&now));
        out << "date: " << when << "\nhost: " << host << "\ncpu:" << FirstLineWith("/proc/cpuinfo", "model name")
            << "\nhardware_threads: " << std::thread::hardware_concurrency() << "\njobs: " << FLAGS_jobs
            << "\nle_demo: " << le_demo << "\n";
#ifdef NDEBUG
        out << "build: optimised (NDEBUG)\n";
#else
        out << "build: NOT optimised; use -c opt or --config=release for meaningful timings\n";
#endif
    }

    int Run(char** argv)
    {
        using namespace le_planners;
        if(FLAGS_bench.empty())
        {
            std::cerr << gflags::ProgramUsage() << "\n";
            return 1;
        }
#ifndef NDEBUG
        LOG(WARNING) << "le_bench was built without optimisation; build with -c opt (or --config=release) for timings";
#endif
        if(FLAGS_jobs > 1)
            LOG(WARNING) << "--jobs=" << FLAGS_jobs << ": parallel runs compete for CPU and memory, so times are noisier";

        const io::PathResolver paths(argv[0]);
        std::string            rf_error;
        std::unique_ptr<Runfiles> runfiles(Runfiles::Create(argv[0], &rf_error));

        const config::BenchConfig cfg     = bench::LoadBenchConfig(paths.Resolve(FLAGS_bench));
        const fs::path            out_dir = OutDir(cfg.name());
        CleanOutDir(out_dir);
        const bench::BenchPlan plan = bench::MakePlan(cfg, paths, out_dir, SplitComma(FLAGS_planners), FLAGS_seeds);
        {
            std::string text;
            google::protobuf::TextFormat::PrintToString(cfg, &text);
            std::ofstream(out_dir / "bench.conf") << text;
        }

        bench::RunnerOptions ropt;
        ropt.le_demo = FindLeDemo(runfiles.get());
        ropt.jobs     = FLAGS_jobs;
        if(runfiles)
            ropt.env = runfiles->EnvVars();  // le_demo finds configs and data through our runfiles
        WriteEnvironment(out_dir, ropt.le_demo);

        LOG(INFO) << "benchmark " << cfg.name() << ": " << plan.runs.size() << " runs (" << plan.planners.size()
                  << " planners x " << plan.scenes.size() << " scenes x seeds), output " << out_dir.string();

        std::vector<bench::RunRow> rows;
        std::size_t                finished = 0;
        bench::RunAll(plan, ropt, g_stop,
                      [&](const std::size_t i, const bench::RunOutcome& o)
                      {
                          const auto& spec = plan.runs[i];
                          rows.push_back({spec, o});
                          std::ostringstream line;
                          line << "[" << ++finished << "/" << plan.runs.size() << "] " << spec.planner << " on " << spec.scene
                               << ", seed " << spec.seed << ": " << o.Status();
                          if(o.result)
                              line << " in " << o.result->seconds() << " s";
                          if(o.IsError())
                              line << " (see " << o.log_path << ")";
                          LOG(INFO) << line.str();
                      });
        if(g_stop)
            LOG(WARNING) << "interrupted: the report covers the " << rows.size() << " finished runs";

        // Keep the CSV in plan order, whatever order the runs finished in.
        std::sort(rows.begin(), rows.end(), [&](const bench::RunRow& a, const bench::RunRow& b)
                  { return std::tie(a.spec.seed, a.spec.scene, a.spec.planner) < std::tie(b.spec.seed, b.spec.scene, b.spec.planner); });

        bench::WriteRunsCsv(rows, out_dir / "runs.csv");
        bench::WriteTracesCsv(rows, out_dir / "traces.csv");
        const auto summary = bench::Summarize(plan, rows);
        bench::WriteSummaryCsv(summary, out_dir / "summary.csv");
        const std::string md =
            bench::SummaryMarkdown(plan, summary, rows.size()) + bench::CostOverTimeMarkdown(plan, rows);
        std::ofstream(out_dir / "summary.md") << md;
        std::cout << "\n" << md << "\nResults: " << out_dir.string() << "\n";

        int errors = 0;
        for(const auto& r : rows)
            errors += r.outcome.IsError() ? 1 : 0;
        if(errors > 0)
            LOG(WARNING) << errors << " run(s) crashed, were killed, or failed to start; see the logs/ folder";
        return 0;
    }
}

int main(int argc, char** argv)
{
    gflags::SetUsageMessage("le_bench --bench=<benchmark.conf> [--planners=a,b] [--seeds=N] [--jobs=N]");
    FLAGS_logtostderr = true;
    gflags::ParseCommandLineFlags(&argc, &argv, true);
    google::InitGoogleLogging(argv[0]);
    std::signal(SIGINT, [](int) { g_stop = true; });
    try
    {
        return Run(argv);
    }
    catch(const std::exception& e)
    {
        LOG(ERROR) << e.what();
        return 1;
    }
}
