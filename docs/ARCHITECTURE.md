# le_planners architecture

## Layers

```
apps/le_demo, apps/le_tools, apps/le_bench   command line (gflags, glog), wiring
le_planners/bench                                 benchmark plan, process runner, statistics, reports
        │
le_planners/planners/*                            one adapter per planner, self-registering
le_planners/planning (Planner, PlannerContext, PlannerListener, PlannerResult, searches)
le_planners/tamp (problem, robot, decomposition, PDDL, fast-downward, planner)
le_planners/abstraction (tri, prm -> algo::Roadmap)     le_planners/viz (Rerun, optional)
le_planners/robots (Vehicle: car, snake, bullet_car)
le_planners/scene, le_planners/geometry, le_planners/io, le_planners/core, le_planners/proto
        │
le_planners/algo                                  header-only, C++20 standard library only
third_party/triangle, third_party/pas      vendored
```

Arrows point down only. Nothing in `le_planners/algo` knows about scenes, protobuf, the registry, Rerun or Bullet.

## The reusable algorithm library (`le_planners/algo`)

Every algorithm is a template constrained by small concepts. Each lives in its own header:

| Concept / type | What you provide |
|---|---|
| `SearchGraph<G, Key>` | `OutEdges(u, out)`, `IsGoal(u)`, `Heuristic(u)` |
| `Vehicle<V>` | stateful simulator: `Get/SetState`, `GetCfg`, `StartSteerToPosition/Stop`, `SteerToPosition/Stop`, `SampleControl`, `SimulateOneStep`, `IsStateValid`, `SampleCfg`, `DistanceCfg`, `GetSpeed` |
| `Roadmap` (value type) | regions (centre, neighbours, edge lengths and weights) + `locate` + `sample_in_region` |
| `MultiAgentSearchFn` | `(MultiAgentQuery, Rng&) -> MultiAgentPaths` |
| `Rng` | any `std::uniform_random_bit_generator` (default `std::mt19937_64`) |
| `Termination` | iterations, seconds, stop callback |

See [ALGORITHMS.md](ALGORITHMS.md) for the catalogue. See `tests/algo/*_test.cpp` for one usage example per algorithm.

## Framework

```
RunConfig (.textproto)
  ├─ scene     → io::Load*Scene / tamp::LoadProblem   → Scene
  ├─ robot     → VehicleRegistry::Create(type, Any)    → one Vehicle per robot
  ├─ planner   → PlannerRegistry::Create(type, Any)    → Planner
  ├─ abstraction (used by planners) → AbstractionRegistry → algo::Roadmap
  └─ search      (used by planners) → SearchRegistry      → algo::MultiAgentSearchFn

Planner::Solve(PlanningProblem&, PlannerContext&) → PlannerResult
  PlannerContext = { Rng, Termination, Metrics, ListenerSet }
```

### Registration flow

1. A component file ends with `LE_REGISTER_PLANNER(Class, "name", "description")`. The same pattern exists for vehicles, abstractions and searches.
2. The macro defines a namespace-scope `bool` whose initialiser runs before `main()` and adds a factory to `Registry<Base, Args...>::Instance()`. That registry instance is a function-local static, the only singleton in le_planners.
3. The library is declared with `le_component_library` (`alwayslink = True`), so the linker keeps the object file even though nothing references it.
4. `le_demo` looks the component up by the `type` string in the config.

### Configuration

Configuration is typed Protocol Buffers (`le_planners/proto`). Every component receives a `google.protobuf.Any` with *its own* options message:

```textproto
planner {
  type: "rrt"
  options { [type.googleapis.com/le_planners.config.RrtOptions] { goal_bias: 0.1 } }
}
```

`ResolveOptions(any, defaults)` fills the defaults in code and merges the user's message on top. All scalars are proto3 `optional`, so explicit zeros win.

### Planner families on one interface

| Family | Planners | Uses |
|---|---|---|
| single robot | rrt, eplanner, follow | `vehicles[0]`, `scene.goals[0]` (follow: waypoints from the config) |
| team | coop, coord, priority, priority_rrt, centralized, gplanner, discrete | all vehicles, roadmap, search |
| task + motion | tamp, tamp_smap, tamp_one | `scene.tamp` problem, its own robot model, fast-downward |

All three return a `PlannerResult`: one trajectory per robot, plus `tracks` for carried objects and `discrete_paths` for the discrete planner.

### Visualisation (Rerun)

`viz::RerunListener` implements `PlannerListener`. Planners call the listener only when `!ctx.listeners.Empty()`, so a run without `--viz` does no visualisation work at all.

| Entity path | Content | Timeline |
|---|---|---|
| `world/scene/obstacles`, `walls`, `goals`, `starts/robot_<r>` | workspace | static |
| `world/abstraction/edges`, `nodes` | roadmap | static |
| `world/planner/tree/robot_<r>/batch_<k>` | tree edges, logged in batches of `viz.tree_batch` | `expansion` |
| `world/planner/discrete/robot_<r>` | discrete paths | static |
| `world/solution/robot_<r>/path` | solution path | static |
| `world/robots/robot_<r>/body`, `world/objects/<name>/body` | animated footprints | `step` |
| `metrics/summary` | status and all metrics | static |

## Files and data

- `configs/*.textproto` holds one demo per planner.
- `data/` holds the scenes (multi-robot, ICAPS'17, follow, TAMP), read by `le_planners/io`.
- `benchmarks/*.textproto` holds the `le_bench` benchmarks.
- `docs/papers/` holds the papers the research planners come from.
