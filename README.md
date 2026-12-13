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

- The view shows the scene, the roadmap and the tree while the planner runs. After planning, the robots move along the solution to their goals.
- The **Log** panel shows the planner's messages.
- Push Ctrl-C to stop. The first Ctrl-C stops the planner. The next Ctrl-C closes the page.

The papers compare these algorithms with the baselines `rrt`, `centralized`, `priority` and `priority_rrt`. Each baseline has a config in `configs/`. [docs/papers/](docs/papers/README.md) shows where each paper is in the code.

The framework also has `rrt_star`, an anytime RRT*: it makes its path shorter until the time limit. See [docs/rrt_star_report.md](docs/rrt_star_report.md).

```bash
./le run configs/rrt_star.conf --viz
./le run configs/rrt_star.conf --viz connector.dubins={}   # a car that drives forward only
```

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
- `--viz save`: record the run. Do not show it.
- `http://localhost:9090/` lists the open runs and the saved runs.

The page has one 3-D view, a **Log** panel, a **Best cost** panel and a **Result** panel. The timeline shows the seconds from the start of the run. Move the time cursor back to see the tree at an earlier time. The Log panel then shows the messages up to that time.

A planner that changes its tree (RRT* rewires it) shows the tree as it was at the time cursor. An anytime planner also shows its best path so far, and the Best cost panel shows its cost over time.

To use a port other than 9090, set `LE_VIZ_PORT`.

### Debug a planner

The control bar above the view controls the planner:

| Button | Effect |
|---|---|
| Pause | Stop before the next iteration. |
| Step N | Do N iterations, then pause. Enter in the number box does the same. |
| Continue | Continue the run. |
| Stop | Stop the planner, as Ctrl-C does. |

- `--pause-at N`: pause after N iterations. `--pause-at 0` pauses before the first iteration.
- When the planner pauses, the time limit stops too.
- Write messages with `LOG(INFO)` and `LOG(ERROR)` (glog). They show in the terminal and in the Log panel, at their time. `algo/rrt.hpp` shows an example: one message for each iteration.
- `--no-log`: do not show `LOG(INFO)` messages. `LOG(ERROR)` messages always show.

```bash
./le run configs/rrt.conf --pause-at 100      # pause after iteration 100
./le run configs/rrt.conf --no-log            # no messages
```

### Saved runs

Each run is saved in `out/runs/<name>/`: the config, the seed, the result and the command. A run with `--viz` also has its recording.

```bash
./le runs                       # list the saved runs
./le view coop_icaps17          # show the recording of a saved run
./le again coop_icaps17         # do the same run again, iteration for iteration
./le again rrt --until 500      # do the same run again, and stop after iteration 500
./le again rrt goal_bias=0.2    # do the run again with a change
```

`./le again` uses the same config, seed and number of iterations. It does not use the time limit, so the run is the same on all computers. The Open button on `http://localhost:9090/` also shows a recording.

### Make a scene

Open `http://localhost:9090/edit/`.

1. Open a scene, or start with an empty scene.
2. Draw obstacles with the Rectangle and Polygon tools.
3. Add robots with the Robot tool. Click the start, then the goal. Drag the white dot to turn the robot.
4. Read the Checks. They show robots that touch obstacles or are too near each other.
5. Give a name. Push Save. The editor writes `data/multi_robot/<name>/` and `configs/scenarios/<name>.conf`.
6. Select a planner. Push Run. The run opens in a new tab.

The editor makes multi-robot scenes only.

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

One command makes a new planner that builds, runs, shows in the viewer and goes into a benchmark:

```bash
./le new planner foo
./le test //tests/algo:foo_test
./le run configs/foo.conf --viz
```

It writes the algorithm (`le_planners/algo/foo.hpp`, a tree search to start from), the planner, the config message, a demo config and a test. It also adds the planner to `run_config.proto` and to the BUILD files. A new algorithm starts in `Iterate()`.

The tree hooks (`TreeObserver` in [`algo/tree.hpp`](le_planners/algo/tree.hpp)) send the tree to the viewer: new vertices, vertices that get a new parent (`Reparent`), and better solutions. An anytime planner records its best cost in a `CostTrace` ([`algo/anytime.hpp`](le_planners/algo/anytime.hpp)) and gives it to `Finish`. Then the viewer and `./le bench` show its cost over time. [`algo/rrt_star.hpp`](le_planners/algo/rrt_star.hpp) uses all of them.

Optimal planners need an exact local planner. A robot can only steer towards a point. A connector ([`algo/connector.hpp`](le_planners/algo/connector.hpp)) joins two configurations exactly: straight lines, Dubins paths, or another connector with the same three members.

To make the files by hand, the example planner `straight_line` shows all the steps: [`straight_line_planner.cpp`](le_planners/planners/example/straight_line_planner.cpp).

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
./le bench benchmarks/multi_robot.conf --seeds 5
./le bench benchmarks/smoke.conf --planners rrt,eplanner
```

The results are in `out/bench/<name>/`. Open `report.html` in a browser. It shows, for each scene:

- the share of runs solved within each time,
- the best cost over time: the median over the seeds, with a 95% confidence band,
- the path length of each solved run.

`summary.md` has the same numbers as tables. `runs.csv` has one row for each run, and `traces.csv` has the best cost over time of each run. Times are to the first solution, also for anytime planners, which go on to the time limit.

The schema is [`bench.proto`](le_planners/proto/bench.proto). To compare two values of one field, give the same config twice with a `set`. `benchmarks/single_robot.conf` and `benchmarks/rrt_star.conf` show how. The benchmark runs do not write `LOG(INFO)` messages, because the messages use time.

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
