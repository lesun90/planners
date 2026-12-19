# Architecture of le_planners: algorithms, robots, planners and apps

le_planners is a set of Bazel packages in layers. The algorithms sit at the bottom as C++20 templates over a robot concept. The planners above them turn a config into a run of one algorithm. The apps at the top run the planners and record what they do.

## The layers

<!-- layers.py: begin -->
```mermaid
flowchart TD
    abstraction[abstraction]
    algo[algo]
    bench[bench]
    boost_graph[(Boost Graph)]
    bullet[(Bullet)]
    core[core]
    examples[examples]
    geometry[geometry]
    io[io]
    le_bench[le_bench]
    le_demo[le_demo]
    le_tools[le_tools]
    pas[pas]
    planners[planners]
    planning[planning]
    proto[proto]
    rerun_sdk[(Rerun)]
    robots[robots]
    scene[scene]
    tamp[tamp]
    triangle[triangle]
    viz[viz]
    abstraction --> robots
    bench --> io
    examples --> algo
    geometry --> algo
    geometry --> triangle
    io --> core
    io --> proto
    io --> scene
    le_bench --> bench
    le_bench --> le_demo
    le_demo --> planners
    le_demo --> viz
    le_tools --> io
    pas --> boost_graph
    planners --> planning
    planners --> tamp
    planning --> pas
    planning --> robots
    robots --> bullet
    robots --> core
    robots --> proto
    robots --> scene
    scene --> geometry
    tamp --> abstraction
    tamp --> io
    viz --> planning
    viz --> rerun_sdk
```
<!-- layers.py: end -->

An arrow means "depends on". An arrow that a longer path already implies is left out: `planners` also depends on `algo` directly, and the path through `planning` stands for it. Cylinders are outside libraries. glog, gflags and protobuf are left out, since most packages use them.

[`scripts/layers.py`](../scripts/layers.py) draws this diagram from `bazel query`, so it shows the dependencies the build uses. The same script checks the rules in the table below and exits 1 if one breaks:

```bash
./le shell -c "python3 scripts/layers.py --check"
```
```
ok    algo depends on nothing else in the repository, and outside it on glog only
ok    a planner does not depend on another planner
ok    le_planners does not depend on the apps, and only the apps depend on viz
ok    le_bench links no planner: it runs le_demo, one process per run
ok    Bullet comes in through one target (//le_planners/robots:bullet_car)
ok    Rerun comes in through one target (//le_planners/viz:viz)
ok    Boost Graph comes in through one target (//third_party/pas:pas)
```

| Package | What it holds | Its rule |
|---|---|---|
| [`algo`](../le_planners/algo/) | The algorithms, header-only: trees, RRT, RRT*, HSL-RRT*, Hybrid A*, Reeds-Shepp, road coordinates, graph search, nearest neighbours, the multi-robot planners, WHCA* and SIPP | The standard library and glog only. A robot is any type that meets the `Vehicle` concept. |
| [`geometry`](../le_planners/geometry/), [`scene`](../le_planners/scene/) | Polygons, triangulation ([Triangle](../third_party/triangle/)), grids; the scene: obstacles, starts, goals, parking lots, roads | Geometry and data, no planning. |
| [`core`](../le_planners/core/), [`proto`](../le_planners/proto/) | The registry of components, and every config message: `RunConfig`, one message per planner, robot, abstraction and search | A config is data. `./le describe` reads its fields from the messages. |
| [`robots`](../le_planners/robots/) | The car, the car with trailers, the disc, the Bullet raycast car: `le_planners::Vehicle` | Each one satisfies `algo::Vehicle`. Bullet only enters through `bullet_car`. |
| [`abstraction`](../le_planners/abstraction/) | The roadmaps that guide the trees: a PRM seeded per triangle, the triangulation | A roadmap is an interface; planners pick one by config. |
| [`planning`](../le_planners/planning/) | The `Planner` interface, the problem, the listeners; the multi-agent searches as plug-ins (WHCA*, SIPP, Push and Swap through [`pas`](../third_party/pas/)) | One interface for every planner. |
| [`planners`](../le_planners/planners/), [`tamp`](../le_planners/tamp/) | One target per planner: it reads its config, runs one `algo` template on the robots, and reports to the listeners. `tamp` adds INTERACT's PDDL and fast-downward. | No planner depends on another. |
| [`io`](../le_planners/io/) | Loading configs and scenes, `field=value` changes on the command line | |
| [`viz`](../le_planners/viz/) | Listeners: the trace that the browser viewer reads, and Rerun | Only the apps depend on it. A planner sees a `PlannerListener`, not a viewer. |
| [`bench`](../le_planners/bench/) | Plans of runs, statistics, the HTML report | It links no planner. |
| [`le_demo`](../apps/le_demo/), [`le_bench`](../apps/le_bench/), [`le_tools`](../apps/le_tools/) | One run; many runs, each a `le_demo` process; query generation | `le_demo` is the only binary that links every planner. |

## The algorithms need only the standard library

`algo` is a header-only library with one dependency, glog. [`examples/algo_standalone.cpp`](../examples/algo_standalone.cpp) uses it with no scene, simulator, registry or viewer: A* on a grid, a kinodynamic RRT for a toy point robot, and Cooperative A* for two agents that swap sides.

```bash
./le shell -c "bazel run //examples:algo_standalone"
```
```
A*: found=1 cost=18 path length=19
RRT: solved=1 vertices=243 path length=14.4
Coop A*: solved=1
  agent 0: 0 1 2 3 4
  agent 1: 4 3 2 1 0
```

The algorithms take the robot as a template parameter. A robot is a stateful simulator: the planner sets its state, steers it toward a target and steps it forward. [`algo/vehicle.hpp`](../le_planners/algo/vehicle.hpp):

```cpp
template <typename V>
concept Vehicle = requires(V& v, const V& cv, const State& s, const Cfg& c, const Point2& target, Rng& rng) {
    { cv.GetState() } -> std::convertible_to<State>;
    v.SetState(s);
    v.SteerToPosition(target, rng);
    v.SimulateOneStep(rng);
    { v.IsStateValid() } -> std::convertible_to<bool>;
    { v.SampleCfg(rng) } -> std::convertible_to<Cfg>;
    // ... and 8 more members
};
```

The framework's robots derive from one runtime class, [`robots/vehicle.hpp`](../le_planners/robots/vehicle.hpp), which ends with `static_assert(algo::Vehicle<Vehicle>)`. The example's `PointRobot` is a class of its own with the same members, and the same `static_assert`.

## One interface for every planner

A single robot, a team and a task-and-motion problem all go through the same call. [`planning/planner.hpp`](../le_planners/planning/planner.hpp):

```cpp
class Planner
{
public:
    virtual ~Planner() = default;
    [[nodiscard]] virtual PlannerResult Solve(PlanningProblem& problem, PlannerContext& ctx) = 0;
};
```

`PlanningProblem` holds the scene, one vehicle per robot, and the run's config. `PlannerContext` holds the random generator, the termination (time or iterations), the metrics and the listeners. `PlannerResult` holds one trajectory per robot, the metrics and, for an anytime planner, the best cost over time.

A planner is a short adapter. The whole of [`planners/rrt_planner.cpp`](../le_planners/planners/rrt_planner.cpp), less its includes:

```cpp
class RrtPlanner : public Planner
{
public:
    explicit RrtPlanner(const google::protobuf::Message& options)
    {
        config::RrtConfig d;
        d.set_goal_bias(0.05);
        opt_ = ResolveOptions(options, d);
    }

    PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
    {
        RequireRobots(p, "rrt", true);
        WireMetrics(p, ctx);
        const auto start = std::chrono::steady_clock::now();
        algo::Rrt<Vehicle> rrt(*p.vehicles[0], p.scene.goals[0],
                               {.extend    = ToExtend(opt_.extend()),
                                .goal_bias = opt_.goal_bias(),
                                .nn        = {.backend = opt_.nearest_neighbors() == config::NN_LINEAR
                                                             ? algo::NnBackend::kLinear
                                                             : algo::NnBackend::kGnat}});
        rrt.observer      = TreeEdges(ctx, 0);
        const auto status = rrt.Run(ctx.termination, ctx.rng);
        ctx.metrics.Set("Vertices", rrt.GetTree().Size());
        return Finish("rrt", status, OneRobot(rrt.Solution()), p, ctx, start);
    }

private:
    config::RrtConfig opt_;
};

LE_REGISTER_PLANNER(RrtPlanner, config::RrtConfig, "rrt", "Kinodynamic RRT with PID steering")
```

The algorithm is in [`algo/rrt.hpp`](../le_planners/algo/rrt.hpp). The adapters of the other planners have the same shape:

| Planner | Adapter | Algorithm |
|---|---|---|
| RRT | [`rrt_planner.cpp`](../le_planners/planners/rrt_planner.cpp), 44 lines | [`rrt.hpp`](../le_planners/algo/rrt.hpp), 123 lines |
| eplanner | [`eplanner.cpp`](../le_planners/planners/eplanner.cpp), 51 | [`region_guided_tree.hpp`](../le_planners/algo/region_guided_tree.hpp), 210 |
| cooperative | [`coop_planner.cpp`](../le_planners/planners/coop_planner.cpp), 53 | [`cooperative_planner.hpp`](../le_planners/algo/cooperative_planner.hpp), 242 |
| RRT* | [`rrt_star_planner.cpp`](../le_planners/planners/rrt_star_planner.cpp), 74 | [`rrt_star.hpp`](../le_planners/algo/rrt_star.hpp), 356 |
| Hybrid A* | [`hybrid_astar_planner.cpp`](../le_planners/planners/hybrid_astar_planner.cpp), 169 | [`hybrid_astar.hpp`](../le_planners/algo/hybrid_astar.hpp), 649 |

**Registration.** `LE_REGISTER_PLANNER` adds a factory to a registry before `main()` ([`core/registry.hpp`](../le_planners/core/registry.hpp)). The name `"rrt"` is the planner's field in `RunConfig`'s `planner` oneof, and `RrtConfig` is that field's message. At startup `le_demo` checks that every registration matches its field, so a planner and its config cannot drift apart. Robots, abstractions and multi-agent searches register the same way. Their libraries link with `alwayslink`, through the `le_component_library` macro ([`bazel/defs.bzl`](../bazel/defs.bzl)), so the linker cannot drop a registration that nothing calls.

**A new planner** takes three commands:

```bash
./le new planner foo                 # algorithm, planner, config message, demo config, test: all registered
./le test //tests/algo:foo_test
./le run configs/foo.conf --viz
```

## One run, from config to viewer

[`apps/le_demo/main.cpp`](../apps/le_demo/main.cpp), in order:

1. Read the config, a text protobuf `RunConfig`, and apply the `field=value` changes from the command line ([`io/overrides.cpp`](../le_planners/io/overrides.cpp)).
2. Load the scene, create one vehicle per robot from the robot registry, and the planner from the planner registry.
3. Seed the `PlannerContext`. Set the time limit, or with `--deterministic` only an iteration limit.
4. Add the listeners. The `TraceWriter` ([`viz/trace_writer.cpp`](../le_planners/viz/trace_writer.cpp)) writes each iteration, tree edge, best path and the solution to `trace.jsonl`.
5. Call `Solve`. Print the status, time, iterations, metrics and the result's fingerprint.

The planner never knows who listens. `./le run --viz` serves the trace through [`scripts/le_gateway.py`](../scripts/le_gateway.py) to the viewer ([`scripts/le_viewer.html`](../scripts/le_viewer.html)), live while the planner runs and afterwards from `out/runs/<name>/`. The GIFs on the [planner pages](README.md) are frames of that viewer.

## Same seed, same run

Each run prints a fingerprint: a 64-bit hash of its status and of every robot's states, bit for bit (`Fingerprint` in [`planning/planner.hpp`](../le_planners/planning/planner.hpp)). With an iteration limit in place of a time limit, a run depends only on its seed. [`scripts/check_reproducible.sh`](../scripts/check_reproducible.sh) runs a demo twice and compares:

```bash
for d in rrt rrt_star coop park; do scripts/check_reproducible.sh $d 2000; done
```
```
reproducible: rrt fingerprint 0xf63ff2893b83f8c5
reproducible: rrt_star fingerprint 0xbaa2c1958037844e
reproducible: coop fingerprint 0x07295d91aa94b524
reproducible: park fingerprint 0x20388f402fcd5491
```

Every run saves its config, seed and limits in `out/runs/<name>/`. `./le again <name>` runs it again with no time limit and the iteration count it reached, so the run is the same on every computer. `./le again <name> goal_bias=0.2` runs it again with one change.

## Comparing planners

`./le bench benchmarks/<name>.conf` runs planners × scenes × seeds ([`proto/bench.proto`](../le_planners/proto/bench.proto)). Each run is a separate `le_demo` process: a run that crashes is recorded as crashed, and one that runs past its limit is killed and recorded as killed. It writes `report.html` (success over time, best cost over time, path lengths), `summary.md`, `runs.csv` and `traces.csv` to `out/bench/<name>/`. The configs are in [`benchmarks/`](../benchmarks/).

## From the papers to the code

Each planner page has a table from the paper's sections and algorithms to the functions that implement them: [eplanner](planners/eplanner.md#paper) for [IROS14], [INTERACT](planners/tamp.md#paper) for [JETAI16], [the cooperative planner](planners/coop.md#papers) for [ICAPS17] and [JAIR18]. Code comments cite the papers by these tags. [`docs/papers/`](papers/README.md) has the PDFs and the list of files per paper.

## Tests

`./le test` runs 34 Bazel tests ([`tests/`](../tests/)). [`tests/algo/`](../tests/algo/) tests the algorithms on small scenes that each test builds ([`fixtures.hpp`](../tests/algo/fixtures.hpp)). The rest test what the viewer and the benchmark read: the trace and the debug drawing, the statistics, the `field=value` changes.
