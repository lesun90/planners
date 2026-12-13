# le_planners

Sampling-based motion planners with dynamics, for one robot, robot teams, and task-and-motion planning. C++20, Bazel, Docker.

## Run the algorithms of the papers

You need only Docker. The first command builds the Docker image. This occurs one time and takes some minutes.

| Paper | Algorithm | Command |
|---|---|---|
| [IROS14](docs/papers/le2014.pdf): *Guiding Sampling-Based Tree Search for Motion Planning with Dynamics via Probabilistic Roadmap Abstractions* | Tree search guided by a roadmap abstraction | `./le run configs/eplanner.conf --viz` |
| [JETAI16](docs/papers/PaperJETAI16.pdf): *Interactive Search for Action and Motion Planning with Dynamics* | Action and motion planning (INTERACT) | `./le run configs/tamp.conf --viz` |
| | Variants: SMAP, one fixed action plan | `./le run configs/tamp_smap.conf --viz`<br>`./le run configs/tamp_one.conf --viz` |
| [ICAPS17](docs/papers/PaperICAPS17.pdf): *Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics* | Cooperative multi-robot planner, Cooperative A* | `./le run configs/coop_icaps17.conf --viz` |
| [JAIR18](docs/papers/PaperJAIR18.pdf): *Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion Planning* | Cooperative planner with SIPP | `./le run configs/coop_sipp.conf --viz` |
| | Cooperative planner with Push and Swap | `./le run configs/coop_pas.conf --viz` |
| | Cooperative planner with the Bullet physics car | `./le run configs/coop_bullet.conf --viz` |
| No paper ([project page](https://withduong.com/research/wp-follow-mp/)) | Waypoint following inside tubes, with a car | `./le run configs/follow.conf --viz` |
| | Waypoint following with a car that pulls 3 trailers | `./le run configs/follow_snake.conf --viz` |

The command shows a link, for example `http://localhost:9090/coop_icaps17/`. Open the link in a browser.

- The **Search** panel shows the roadmap and the tree while the planner runs.
- The **Solution** panel shows the robots. After planning, the robots move along the solution to their goals.
- Push Ctrl-C to stop. The first Ctrl-C stops the planner. The next Ctrl-C closes the page.

The papers compare these algorithms with the baselines `rrt`, `centralized`, `priority` and `priority_rrt`. Each baseline has a config in `configs/`. [docs/papers/](docs/papers/README.md) shows where each paper is in the code.

## Use the framework

### Run a planner

```bash
./le run CONFIG.conf [options] [field=value ...]
./le run PLANNER SCENE.conf [options] [field=value ...]
```

- `configs/*.conf`: one demo for each planner.
- `configs/scenarios/*.conf`: scenes only. Give a PLANNER with them.
- `field=value`: change one field of the config. Example: `min_steps=30`, `search.sipp={}`.

```bash
./le run coop configs/scenarios/case1.conf --robots 3 --time 60
./le run rrt configs/scenarios/case4_one_robot.conf goal_bias=0.2
./le run configs/coop.conf --search sipp --print-config   # show the config, do not run
./le list                                                 # planners, robots, abstractions, searches
./le describe coop                                        # the fields of a planner or a component
./le run --help                                           # all options
```

The exit code is 0 if the planner finds a solution, 2 if not, and 1 for an error.

### View a run

- `--viz`: show the run live in the browser.
- `--viz save`: record the run to `out/<name>.rrd`.
- `./le view out/<name>.rrd`: show a recording in the browser.
- `http://localhost:9090/` lists the open runs.

To use a port other than 9090, set `LE_VIZ_PORT`.

### Write a config

A config is a protobuf text file. The schema is [`run_config.proto`](le_planners/proto/run_config.proto). The planner block selects the planner and holds its robot, abstraction, search and fields.

```
name: "coop"
termination { max_seconds: 120 }
scene { multi_robot { scene_file: "data/multi_robot/case1/case1.txt" query_file: "data/multi_robot/case1/case1query0.txt" } }

coop {
  robot { car {} }                     # car | snake | bullet_car
  abstraction { prm {} }               # prm | tri
  search { coop_astar { depth: 5 } }   # coop_astar | sipp | pas
  min_steps: 20
}
```

If you do not set a field, the planner uses its default value. The `.proto` files show the default values.

### Add a planner

The example planner `straight_line` shows all the steps: [`straight_line_planner.cpp`](le_planners/planners/example/straight_line_planner.cpp).

1. Write the config message `FooConfig` in `le_planners/proto/planners/foo.proto`.
2. Add `FooConfig foo = N;` to the `planner` oneof in `run_config.proto`.
3. Write a class that derives from `Planner`. Get its options with `ResolveOptions`.
4. Register the class: `LE_REGISTER_PLANNER(FooPlanner, config::FooConfig, "foo", "description")`.
5. Add a `le_component_library` target. Add the target to `planners` in `le_planners/planners/BUILD.bazel`.
6. Write `configs/foo.conf`.
7. Run it: `./le run configs/foo.conf --viz`.

At startup, `le_demo` makes sure that each registered name agrees with a member of the oneof. Robots, abstractions and searches use the same pattern (`LE_REGISTER_VEHICLE`, `LE_REGISTER_ABSTRACTION`, `LE_REGISTER_SEARCH`).

The algorithms in `le_planners/algo/` use only the C++ standard library and glog. You can use them in other projects. See [`examples/algo_standalone.cpp`](examples/algo_standalone.cpp) and `tests/algo/`.

### Compare planners

```bash
./le shell
bazel run -c opt //apps/le_bench -- --bench=benchmarks/multi_robot.conf --seeds=5
```

The results are in `out/bench/<name>/`. The schema is [`bench.proto`](le_planners/proto/bench.proto).

### Build and test

```bash
./le build          # bazel build //...
./le test           # bazel test //...
./le shell          # a shell in the container
./le stop           # stop the container
./le setup          # build the image again, after a change to docker/Dockerfile
```

The same seed gives the same run. If the time limit stops a run, `le_demo` shows the command that runs it again exactly.

Build options: `--//:with_rerun=false`, `--//:with_bullet=false`, `--//:with_fast_downward=false`. `--config=minimal` sets all three.
