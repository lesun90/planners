// le_demo: run any registered planner on a scene described by a protobuf
// text-format config.
//
//   le_demo --config=configs/rrt.textproto
//   le_demo --config=configs/coop.textproto --planner=coord --seed=3 --time=30
//   le_demo --config=configs/coop.textproto --viz=connect     (Rerun viewer on the host)
//   le_demo --list
#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/io/loaders.hpp"
#include "le_planners/io/paths.hpp"
#include "le_planners/planning/planner.hpp"
#include "le_planners/planning/search.hpp"
#include "le_planners/proto/result.pb.h"
#include "le_planners/robots/vehicle.hpp"
#include "le_planners/tamp/problem.hpp"
#ifdef LE_WITH_RERUN
#include "le_planners/viz/rerun_listener.hpp"
#endif

#include <gflags/gflags.h>
#include <glog/logging.h>
#include <google/protobuf/text_format.h>

#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdint>
#include <memory>
#include <iomanip>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

DEFINE_string(config, "", "Run configuration (protobuf text format), e.g. configs/rrt.textproto");
DEFINE_string(planner, "", "Override the planner type of the config (see --list)");
DEFINE_int64(seed, -1, "Random seed (default: config seed, else 1)");
DEFINE_double(time, -1, "Time limit in seconds (default: config, else 60)");
DEFINE_int64(max_iterations, -1, "Iteration limit (default: config, else unlimited)");
DEFINE_bool(deterministic, false,
            "Ignore the time limit, so the result depends only on the seed and the iteration limit "
            "(needs --max_iterations or termination.max_iterations). Same as termination.deterministic");
DEFINE_string(viz, "", "Visualisation: none | spawn | connect | save (default: config, else none)");
DEFINE_string(viz_addr, "", "Rerun viewer address for --viz=connect (default: $LE_RERUN_ADDR)");
DEFINE_string(viz_save, "", "Output .rrd file for --viz=save");
DEFINE_string(result, "", "Also write the run's result (le_planners.config.RunResult, text format) to this file (used by le_bench)");
DEFINE_bool(list, false, "List registered planners, vehicles, abstractions and searches, then exit");

namespace
{
    std::atomic<bool> g_stop{false};

    template <typename Registry>
    void PrintRegistry(const char* title)
    {
        std::cout << title << ":\n";
        for(const auto* e : Registry::Instance().List())
            std::cout << "  " << std::left << std::setw(16) << e->name << e->description << "\n";
    }

    le_planners::Scene LoadScene(const le_planners::config::RunConfig& cfg, const le_planners::io::PathResolver& paths)
    {
        const auto& src = cfg.scene();
        if(src.has_multi_robot())
            return le_planners::io::LoadMultiRobotScene(src.multi_robot(), paths);
        if(src.has_follow())
            return le_planners::io::LoadFollowScene(src.follow(), paths);
        if(src.has_tamp())
            return le_planners::tamp::LoadProblem(paths.Resolve(src.tamp().problem_file())).MakeScene();
        throw le_planners::ConfigError("the config has no `scene` section");
    }

    std::string StopReasonName(const le_planners::algo::StopReason r)
    {
        switch(r)
        {
        case le_planners::algo::StopReason::kNone:
            return "none";
        case le_planners::algo::StopReason::kIterations:
            return "iterations";
        case le_planners::algo::StopReason::kTime:
            return "time";
        case le_planners::algo::StopReason::kRequested:
            return "requested";
        }
        return "unknown";
    }

    void WriteResult(const std::string& path, const le_planners::PlannerResult& res, const std::uint64_t seed,
                     const le_planners::algo::TerminationReport& stop)
    {
        le_planners::config::RunResult out;
        out.set_planner(res.planner);
        out.set_status(le_planners::ToString(res.status));
        out.set_seed(seed);
        out.set_seconds(res.seconds);
        out.set_iterations(stop.ticks);
        out.set_stop_reason(StopReasonName(stop.reason));
        std::ostringstream fp;
        fp << "0x" << std::hex << std::setw(16) << std::setfill('0') << le_planners::Fingerprint(res);
        out.set_fingerprint(fp.str());
        out.set_num_robots(static_cast<int>(res.solution.robots.size()));
        double      length = 0;
        std::size_t steps  = 0;
        for(const auto& t : res.solution.robots)
        {
            length += t.Length();
            steps = std::max(steps, t.cfgs.size());
        }
        out.set_path_length(length);
        out.set_solution_steps(static_cast<std::int64_t>(steps));
        for(const auto& [k, v] : res.metrics.values)
            (*out.mutable_metrics())[k] = v;

        std::string text;
        google::protobuf::TextFormat::PrintToString(out, &text);
        std::ofstream f(path);
        f << text;
        if(!f)
            throw le_planners::ConfigError("cannot write the result file " + path);
    }

    int Run(char** argv)
    {
        using namespace le_planners;
        if(FLAGS_list)
        {
            PrintRegistry<PlannerRegistry>("planners");
            PrintRegistry<VehicleRegistry>("vehicles");
            PrintRegistry<AbstractionRegistry>("abstractions");
            PrintRegistry<SearchRegistry>("multi-agent searches");
            return 0;
        }
        if(FLAGS_config.empty())
        {
            std::cerr << gflags::ProgramUsage() << "\n";
            return 1;
        }
        const io::PathResolver paths(argv[0]);

        PlanningProblem problem;
        problem.config       = io::LoadRunConfig(paths.Resolve(FLAGS_config));
        problem.resolve_path = [&paths](const std::string& p) { return paths.Resolve(p); };
        const auto& cfg      = problem.config;
        problem.scene        = LoadScene(cfg, paths);

        // Vehicles: one per robot, placed at its start (TAMP uses its own robot model).
        if(!cfg.scene().has_tamp())
        {
            const std::string type = !cfg.robot().type().empty() ? cfg.robot().type() : (cfg.scene().has_follow() ? "snake" : "car");
            for(const auto& start : problem.scene.starts)
            {
                auto v = VehicleRegistry::Instance().Create(type, problem.scene, cfg.robot().options());
                v->SetStateFromCfg(start);
                problem.vehicles.push_back(std::move(v));
            }
        }

        const std::string planner_type = !FLAGS_planner.empty() ? FLAGS_planner : cfg.planner().type();
        if(planner_type.empty())
            throw ConfigError("no planner: set `planner { type: ... }` in the config or pass --planner");
        auto planner = PlannerRegistry::Instance().Create(planner_type, cfg.planner().options());

        PlannerContext      ctx;
        const std::uint64_t seed = FLAGS_seed >= 0 ? static_cast<std::uint64_t>(FLAGS_seed) : (cfg.has_seed() ? cfg.seed() : 1);
        ctx.rng.seed(seed);
        if(FLAGS_max_iterations > 0)
            ctx.termination.max_iterations = FLAGS_max_iterations;
        else if(cfg.termination().has_max_iterations())
            ctx.termination.max_iterations = cfg.termination().max_iterations();
        const bool deterministic = FLAGS_deterministic || cfg.termination().deterministic();
        if(deterministic)
        {
            if(ctx.termination.max_iterations == std::numeric_limits<long>::max())
                throw ConfigError("--deterministic needs an iteration limit: pass --max_iterations or set termination.max_iterations");
        }
        else
            ctx.termination.max_seconds = FLAGS_time > 0 ? FLAGS_time
                                                         : (cfg.termination().has_max_seconds() ? cfg.termination().max_seconds() : 60);
        algo::TerminationReport stop;
        ctx.termination.on_finish = [&stop](const algo::TerminationReport& r) { stop = r; };
        ctx.termination.stop_requested = [] { return g_stop.load(); };

        std::unique_ptr<PlannerListener> viz;
#ifdef LE_WITH_RERUN
        viz::RerunOptions vo;
        vo.mode       = !FLAGS_viz.empty() ? FLAGS_viz : cfg.viz().mode();
        vo.address    = !FLAGS_viz_addr.empty() ? FLAGS_viz_addr : cfg.viz().address();
        vo.save_path  = !FLAGS_viz_save.empty() ? FLAGS_viz_save : (cfg.viz().has_save_path() ? cfg.viz().save_path() : "out/" + planner_type + ".rrd");
        vo.tree_batch = cfg.viz().has_tree_batch() ? cfg.viz().tree_batch() : 200;
        viz           = viz::MakeRerunListener(vo, "le_" + planner_type);
#else
        if(!FLAGS_viz.empty() && FLAGS_viz != "none")
            LOG(WARNING) << "built without Rerun (--//:with_rerun=false): ignoring --viz=" << FLAGS_viz;
#endif
        if(viz)
            ctx.listeners.Add(viz.get());
        ctx.listeners.OnScene(problem.scene, problem.VehiclePointers());

        LOG(INFO) << "planner " << planner_type << ", " << problem.scene.NumRobots() << " robot(s), seed " << seed
                  << ", limits: " << (ctx.termination.max_iterations == std::numeric_limits<long>::max()
                                          ? std::string("no iteration limit")
                                          : std::to_string(ctx.termination.max_iterations) + " iterations")
                  << ", " << (deterministic ? std::string("no time limit (deterministic)")
                                            : std::to_string(ctx.termination.max_seconds) + " s");
        const PlannerResult res = planner->Solve(problem, ctx);

        if(stop.reason == algo::StopReason::kTime || stop.reason == algo::StopReason::kRequested)
            LOG(WARNING) << "stopped by " << (stop.reason == algo::StopReason::kTime ? "the time limit" : "a stop request")
                         << ", so this result depends on machine speed. To reproduce it exactly:\n  le_demo --config="
                         << FLAGS_config << (FLAGS_planner.empty() ? "" : " --planner=" + FLAGS_planner) << " --seed=" << seed
                         << " --max_iterations=" << stop.ReplayMaxIterations() << " --deterministic";

        std::cout << "planner:     " << res.planner << "\nstatus:      " << ToString(res.status) << "\nseconds:     "
                  << res.seconds << "\nseed:        " << seed << "\niterations:  " << stop.ticks
                  << "\nfingerprint: 0x" << std::hex << std::setw(16) << std::setfill('0') << Fingerprint(res) << std::dec
                  << std::setfill(' ') << "\n";
        for(const auto& [k, v] : res.metrics.values)
            std::cout << "  " << std::left << std::setw(24) << k << v << "\n";
        if(!FLAGS_result.empty())
            WriteResult(FLAGS_result, res, seed, stop);
        return res.status == PlanStatus::kSolved ? 0 : 2;
    }
}

int main(int argc, char** argv)
{
    gflags::SetUsageMessage("le_demo --config=<run.textproto> [--planner=...] [--viz=...]");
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
