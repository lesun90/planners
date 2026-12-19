// le_demo: run any registered planner on a scene described by a protobuf
// config: le_planners.config.RunConfig in text format (configs/*.conf).
//
//   le_demo --config=configs/rrt.conf
//   le_demo --config=configs/scenarios/case1.conf --planner=coord --seed=3 --time=30
//   le_demo --config=configs/rrt_star.conf --trace=out/t.jsonl (for the web viewer, scripts/le_viewer.html)
//   le_demo --config=configs/coop.conf --viz=connect           (Rerun viewer on the host)
//   le_demo --config=configs/rrt.conf goal_bias=0.2 robot.car.max_velocity=6   (change fields)
//   le_demo --list
//   le_demo --describe=rrt                                     (fields of a planner or component)
//   le_demo --config=configs/rrt.conf --save_run=out/runs/rrt  (keep the config and result of the run)
#include "run_control.hpp"

#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/io/loaders.hpp"
#include "le_planners/io/parking.hpp"
#include "le_planners/io/overrides.hpp"
#include "le_planners/io/paths.hpp"
#include "le_planners/io/road.hpp"
#include "le_planners/planning/planner.hpp"
#include "le_planners/planning/search.hpp"
#include "le_planners/proto/result.pb.h"
#include "le_planners/robots/vehicle.hpp"
#include "le_planners/tamp/problem.hpp"
#include "le_planners/viz/trace_writer.hpp"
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
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <utility>

DEFINE_string(config, "", "Run configuration (le_planners.config.RunConfig, text format), e.g. configs/rrt.conf");
DEFINE_string(planner, "", "Planner to run, for a config that selects none (a scene, configs/scenarios/); see --list");
DEFINE_int64(seed, -1, "Random seed (default: config seed, else 1)");
DEFINE_double(time, -1, "Time limit in seconds (default: config, else 60)");
DEFINE_int64(max_iterations, -1, "Iteration limit (default: config, else unlimited)");
DEFINE_bool(deterministic, false,
            "Ignore the time limit, so the result depends only on the seed and the iteration limit "
            "(needs --max_iterations or termination.max_iterations). Same as termination.deterministic");
DEFINE_string(trace, "", "Write the run, iteration by iteration, to this file for the web viewer "
                        "(scripts/le_viewer.html; ./le run --viz). Turns on the planners' debug drawing");
DEFINE_bool(verbose, false, "Show LOG(INFO) messages (default: warnings and errors only)");
DEFINE_string(viz, "none", "Rerun visualisation: none | spawn | connect | save");
DEFINE_string(viz_addr, "", "Rerun viewer address for --viz=connect (default: $LE_RERUN_ADDR)");
DEFINE_string(viz_save, "", "Output .rrd file for --viz=save (default: out/<planner>.rrd)");
DEFINE_string(viz_record, "", "With --viz=connect or spawn: also record the run to this .rrd file");
DEFINE_int32(viz_tree_batch, 5000, "Log the new tree edges at the latest every N vertices (else once per iteration)");
DEFINE_double(viz_step_seconds, 0.05,
              "After planning, play the solution to a live viewer at this many seconds per step (0: at once)");
DEFINE_string(result, "", "Also write the run's result (le_planners.config.RunResult, text format) to this file (used by le_bench)");
DEFINE_bool(list, false, "List registered planners, vehicles, abstractions and searches, then exit");
DEFINE_string(describe, "", "Print the config message of a planner or component (see --list), then exit");
DEFINE_bool(print_config, false, "Print the run configuration after the command-line changes, then exit");
DEFINE_string(save_run, "", "Write the run's config (config.conf, with the seed) and result (result.txt) to this directory");
DEFINE_int64(pause_at, -1, "Pause after this many iterations (0: before the first); needs --control to go on");
DEFINE_string(control, "", "Unix socket for pause, step, continue and stop (the viewer page)");

namespace
{
    std::atomic<bool> g_stop{false};

    template <typename Registry>
    void PrintRegistry(const char* title)
    {
        std::cout << title << ":\n";
        for(const auto* e : Registry::Instance().List())
            std::cout << "  " << std::left << std::setw(16) << e->name << std::setw(30) << e->options()->name()
                      << e->description << "\n";
    }

    namespace pb = google::protobuf;

    /// Checks that every registration of `Registry` names a member of `oneof`
    /// and reads that member's message. (A member without a registration is a
    /// component left out of this build, e.g. tamp without fast-downward.)
    template <typename Registry>
    void CheckRegistrations(const pb::OneofDescriptor& oneof, const char* what)
    {
        for(const auto* e : Registry::Instance().List())
        {
            const pb::FieldDescriptor* field = oneof.containing_type()->FindFieldByName(e->name);
            if(field == nullptr || field->containing_oneof() != &oneof)
                throw std::logic_error(std::string(what) + " '" + e->name + "' is registered but " +
                                       std::string(oneof.full_name()) + " has no member of that name");
            if(field->message_type() != e->options())
                throw std::logic_error(std::string(what) + " '" + e->name + "' is registered with " +
                                       std::string(e->options()->full_name()) + " but " + std::string(oneof.full_name()) +
                                       "." + e->name + " is a " + std::string(field->message_type()->full_name()));
        }
    }

    void CheckRegistrations()
    {
        using namespace le_planners;
        CheckRegistrations<PlannerRegistry>(*config::RunConfig::descriptor()->FindOneofByName("planner"), "planner");
        CheckRegistrations<VehicleRegistry>(*config::RobotConfig::descriptor()->oneof_decl(0), "vehicle");
        CheckRegistrations<AbstractionRegistry>(*config::AbstractionConfig::descriptor()->oneof_decl(0), "abstraction");
        CheckRegistrations<SearchRegistry>(*config::SearchConfig::descriptor()->oneof_decl(0), "search");
    }

    /// Creates the component `sel` names, with a clear error if this build left it out.
    template <typename Registry, typename... Args>
    auto Create(const char* what, const le_planners::Selection& sel, Args&&... args)
    {
        if(!Registry::Instance().Has(sel.name))
            throw le_planners::ConfigError(std::string(what) + " '" + sel.name +
                                           "' is not built into this le_demo (see --list; tamp needs "
                                           "--//:with_fast_downward, bullet_car --//:with_bullet)");
        return Registry::Instance().Create(sel.name, std::forward<Args>(args)..., *sel.options);
    }

    /// Prints `d` and the messages its fields use, each once.
    void PrintMessage(const pb::Descriptor* d, std::set<const pb::Descriptor*>& done)
    {
        if(!done.insert(d).second)
            return;
        std::cout << d->DebugString();
        for(int i = 0; i < d->field_count(); ++i)
        {
            if(const auto* m = d->field(i)->message_type())
                PrintMessage(m, done);
            if(const auto* e = d->field(i)->enum_type(); e != nullptr && e->containing_type() == nullptr)
                std::cout << e->DebugString();
        }
    }

    /// Prints the config message of the planner or components named `name`.
    int Describe(const std::string& name)
    {
        using namespace le_planners;
        bool       found = false;
        const auto print = [&](const auto* entry, const std::string& header)
        {
            if(entry == nullptr)
                return;
            std::cout << header << "\n# Unset fields keep the defaults in the comments of " << entry->options()->file()->name()
                      << ".\n";
            std::set<const pb::Descriptor*> done;
            PrintMessage(entry->options(), done);
            std::cout << "\n";
            found = true;
        };
        print(PlannerRegistry::Instance().Find(name), "# planner '" + name + "'. In a config: " + name +
                                                          " { <field>: <value> }; on the command line: " + name +
                                                          ".<field>=<value>");
        const auto component = [&](const auto* entry, const std::string& kind)
        {
            print(entry, "# " + kind + " '" + name + "', inside a planner's config: " + kind + " { " + name +
                             " { <field>: <value> } }; on the command line: <planner>." + kind + "." + name +
                             ".<field>=<value>");
        };
        component(VehicleRegistry::Instance().Find(name), "robot");
        component(AbstractionRegistry::Instance().Find(name), "abstraction");
        component(SearchRegistry::Instance().Find(name), "search");
        if(!found)
            std::cerr << "no planner or component named '" << name << "' (see --list)\n";
        return found ? 0 : 1;
    }

    /// `seed`: the run's seed (from --seed or the config); a parking lot
    /// scene draws its start's jitter from it.
    le_planners::Scene LoadScene(const le_planners::config::RunConfig& cfg, const le_planners::io::PathResolver& paths,
                                 const std::uint64_t seed)
    {
        const auto& src = cfg.scene();
        if(src.has_multi_robot())
            return le_planners::io::LoadMultiRobotScene(src.multi_robot(), paths);
        if(src.has_follow())
            return le_planners::io::LoadFollowScene(src.follow(), paths);
        if(src.has_tamp())
            return le_planners::tamp::LoadProblem(paths.Resolve(src.tamp().problem_file())).MakeScene();
        if(src.has_parking())
            return le_planners::io::LoadParkingScene(src.parking(), paths, seed);
        if(src.has_road())
            return le_planners::io::LoadRoadScene(src.road(), paths);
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
        if(res.status == le_planners::PlanStatus::kSolved)
        {
            auto trace = res.cost_trace;
            if(trace.empty())  // a planner that stops at its first solution
                trace.push_back({.seconds = res.seconds, .iteration = stop.ticks, .cost = length});
            out.set_first_solution_seconds(trace.front().seconds);
            for(const auto& p : trace)
            {
                auto* point = out.add_cost_trace();
                point->set_seconds(p.seconds);
                point->set_iteration(p.iteration);
                point->set_cost(p.cost);
            }
        }

        std::string text;
        google::protobuf::TextFormat::PrintToString(out, &text);
        std::ofstream f(path);
        f << text;
        if(!f)
            throw le_planners::ConfigError("cannot write the result file " + path);
    }

    int Run(const int argc, char** argv)
    {
        using namespace le_planners;
        if(FLAGS_list)
        {
            PrintRegistry<PlannerRegistry>("planners (in a config: <name> { ... })");
            PrintRegistry<VehicleRegistry>("vehicles (in a planner's config: robot { <name> { ... } })");
            PrintRegistry<AbstractionRegistry>("abstractions (abstraction { <name> { ... } })");
            PrintRegistry<SearchRegistry>("multi-agent searches (search { <name> { ... } })");
            return 0;
        }
        if(!FLAGS_describe.empty())
            return Describe(FLAGS_describe);
        if(FLAGS_config.empty())
        {
            std::cerr << gflags::ProgramUsage() << "\n";
            return 1;
        }
        const io::PathResolver paths(argv[0]);

        PlanningProblem problem;
        problem.config       = io::LoadRunConfig(paths.Resolve(FLAGS_config));
        problem.resolve_path = [&paths](const std::string& p) { return paths.Resolve(p); };
        if(!FLAGS_planner.empty())
            io::SelectPlanner(problem.config, FLAGS_planner);
        std::string changes;  // the field=value arguments, for the "to reproduce" hint
        for(int i = 1; i < argc; ++i)
        {
            io::ApplyOverride(problem.config, argv[i]);
            changes += std::string(" '") + argv[i] + "'";
        }
        const auto& cfg = problem.config;
        if(FLAGS_print_config)
        {
            std::string text;
            google::protobuf::TextFormat::PrintToString(cfg, &text);
            std::cout << text;
            return 0;
        }
        const std::uint64_t seed = FLAGS_seed >= 0 ? static_cast<std::uint64_t>(FLAGS_seed) : (cfg.has_seed() ? cfg.seed() : 1);
        if(!FLAGS_save_run.empty())
        {
            config::RunConfig saved = cfg;  // with the command line's seed and limits
            saved.set_seed(seed);
            if(FLAGS_time > 0)
                saved.mutable_termination()->set_max_seconds(FLAGS_time);
            if(FLAGS_max_iterations > 0)
                saved.mutable_termination()->set_max_iterations(FLAGS_max_iterations);
            if(FLAGS_deterministic)
                saved.mutable_termination()->set_deterministic(true);
            std::string text;
            google::protobuf::TextFormat::PrintToString(saved, &text);
            std::filesystem::create_directories(FLAGS_save_run);
            std::ofstream out(FLAGS_save_run + "/config.conf");
            out << "# proto-file: le_planners/proto/run_config.proto\n# proto-message: le_planners.config.RunConfig\n"
                << "# The config of a run, with the changes, seed and limits of its command line.\n\n" << text;
            if(!out)
                throw ConfigError("cannot write " + FLAGS_save_run + "/config.conf");
        }
        const std::string planner_type = io::PlannerName(cfg);
        if(planner_type.empty())
            throw ConfigError(FLAGS_config + " selects no planner: name one (./le run PLANNER " + FLAGS_config +
                              ", or le_demo --planner=PLANNER; see --list)");
        const pb::Message& planner_config = *io::PlannerConfig(cfg);
        problem.scene                     = LoadScene(cfg, paths, seed);

        // Vehicles: one per robot, placed at its start, for planners whose config
        // has a robot (TAMP uses its own robot model).
        if(const auto* robot = planner_config.GetDescriptor()->FindFieldByName("robot");
           robot != nullptr && robot->message_type() == config::RobotConfig::descriptor())
        {
            const auto& robot_config = static_cast<const config::RobotConfig&>(
                planner_config.GetReflection()->GetMessage(planner_config, robot));
            const Selection model = Selected(robot_config, cfg.scene().has_follow() ? "snake" : "car");
            for(const auto& start : problem.scene.starts)
            {
                auto v = Create<VehicleRegistry>("vehicle", model, std::as_const(problem.scene));
                v->SetStateFromCfg(start);
                problem.vehicles.push_back(std::move(v));
            }
        }
        auto planner = Create<PlannerRegistry>("planner", Selection{planner_type, &planner_config});

        PlannerContext ctx;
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
        ctx.termination.on_finish      = [&stop](const algo::TerminationReport& r) { stop = r; };
        ctx.termination.stop_requested = [] { return g_stop.load(); };
        if(FLAGS_pause_at >= 0 && FLAGS_control.empty())
            throw ConfigError("--pause_at needs --control: nothing could end the pause (./le run --pause-at shows a "
                              "control bar in the viewer)");
        le_demo::RunControl control(FLAGS_control, FLAGS_pause_at, [] { g_stop = true; }, [] { return g_stop.load(); });
        ctx.termination.clock   = [&control] { return control.Seconds(); };
        ctx.paused_seconds      = [&control] { return control.PausedSeconds(); };
        ctx.termination.on_tick = [&control, &ctx]
        {
            ctx.listeners.OnIteration();
            control.Tick();
        };

        std::unique_ptr<viz::TraceWriter> trace;
        if(!FLAGS_trace.empty())
        {
            trace = std::make_unique<viz::TraceWriter>(FLAGS_trace);
            trace->OnRun(planner_type, seed);
            ctx.listeners.Add(trace.get());
            control.before_wait = [&trace] { trace->Flush(); };
        }

#ifdef LE_WITH_RERUN
        std::unique_ptr<viz::Visualizer> viz;
        viz::RerunOptions vo;
        vo.mode         = FLAGS_viz;
        vo.address      = FLAGS_viz_addr;
        vo.save_path    = !FLAGS_viz_save.empty() ? FLAGS_viz_save : "out/" + planner_type + ".rrd";
        vo.also_save    = FLAGS_viz_record;
        vo.tree_batch   = FLAGS_viz_tree_batch;
        vo.step_seconds = FLAGS_viz_step_seconds;
        vo.clock        = [&control] { return control.Seconds(); };
        viz             = viz::MakeRerunListener(vo, "le_" + planner_type);
#else
        if(FLAGS_viz != "none")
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
        if(trace)
            trace->Flush();
        control.SetPhase(viz ? "playing" : "finished");

        std::cout << "planner:     " << res.planner << "\nstatus:      " << ToString(res.status) << "\nseconds:     "
                  << res.seconds << "\nseed:        " << seed << "\niterations:  " << stop.ticks
                  << "\nfingerprint: 0x" << std::hex << std::setw(16) << std::setfill('0') << Fingerprint(res) << std::dec
                  << std::setfill(' ') << "\n";
        if(!res.cost_trace.empty())
            std::cout << "first solution: " << res.cost_trace.front().seconds << " s, cost "
                      << res.cost_trace.front().cost << "\nbest cost:   " << res.cost_trace.back().cost << " ("
                      << res.cost_trace.size() << (res.cost_trace.size() == 1 ? " improvement)\n" : " improvements)\n");
        for(const auto& [k, v] : res.metrics.values)
            std::cout << "  " << std::left << std::setw(24) << k << v << "\n";
        if(stop.reason == algo::StopReason::kTime || stop.reason == algo::StopReason::kRequested)
        {
            // Stopped by the clock: the result depends on machine speed. A run
            // saved by ./le (--save_run=out/runs/NAME) is replayed with ./le again NAME.
            const std::string again =
                FLAGS_save_run.empty()
                    ? "le_demo --config=" + FLAGS_config + (FLAGS_planner.empty() ? "" : " --planner=" + FLAGS_planner) +
                          " --seed=" + std::to_string(seed) +
                          " --max_iterations=" + std::to_string(stop.ReplayMaxIterations()) + " --deterministic" + changes
                    : "./le again " + std::filesystem::path(FLAGS_save_run).filename().string();
            std::cout << "stopped by " << (stop.reason == algo::StopReason::kTime ? "the time limit" : "a stop request")
                      << "; to repeat it exactly: " << again << "\n";
        }
        if(!FLAGS_result.empty())
            WriteResult(FLAGS_result, res, seed, stop);
        if(!FLAGS_save_run.empty())
            WriteResult(FLAGS_save_run + "/result.txt", res, seed, stop);
#ifdef LE_WITH_RERUN
        if(viz)
        {
            // The robots drive along the solution in the viewer. A Ctrl-C that
            // stopped the planner must not skip it; a new one does.
            std::cout << std::flush;
            g_stop = false;
            viz->PlaySolution([] { return g_stop.load(); });
        }
#endif
        control.SetPhase("finished");
        return res.status == PlanStatus::kSolved ? 0 : 2;
    }
}

int main(int argc, char** argv)
{
    gflags::SetUsageMessage(
        "le_demo --config=<run.conf> [--planner=...] [--viz=...] [field=value ...]\n"
        "  field=value changes the config: seed=3, termination.max_seconds=30, coop.min_steps=30,\n"
        "  coop.search.sipp={}, robot.car.max_velocity=6 (a name that is not a RunConfig field belongs\n"
        "  to the selected planner). --describe=<planner or component> prints its fields.");
    FLAGS_logtostderr = true;  // to the terminal, never to log files
    gflags::ParseCommandLineFlags(&argc, &argv, true);
    // The terminal shows warnings and errors, as plain lines; --verbose (or an
    // explicit --minloglevel) shows LOG(INFO) too, with glog's prefix.
    if(!FLAGS_verbose && gflags::GetCommandLineFlagInfoOrDie("minloglevel").is_default)
    {
        FLAGS_minloglevel = google::GLOG_WARNING;
        FLAGS_log_prefix  = false;
    }
    google::InitGoogleLogging(argv[0]);
    std::signal(SIGINT, [](int) { g_stop = true; });
    try
    {
        CheckRegistrations();
        return Run(argc, argv);
    }
    catch(const std::exception& e)
    {
        LOG(ERROR) << e.what();
        return 1;
    }
}
