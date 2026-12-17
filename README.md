# le_planners

Sampling-based motion planners with dynamics, for one robot, robot teams, and task-and-motion planning. C++20, Bazel, Docker.

## Run the algorithms of the papers

You need only Docker. The first command builds the Docker image, which takes some minutes one time.

| Paper | Algorithm | Command |
|---|---|---|
| [IROS14](docs/papers/le2014.pdf): *Guiding Sampling-Based Tree Search for Motion Planning with Dynamics via Probabilistic Roadmap Abstractions* | [Tree search guided by a roadmap abstraction](docs/planners/eplanner.md) | `./le run configs/eplanner.conf --viz` |
| [JETAI16](docs/papers/PaperJETAI16.pdf): *Interactive Search for Action and Motion Planning with Dynamics* | [Action and motion planning (INTERACT)](docs/planners/tamp.md) | `./le run configs/tamp.conf --viz` |
| | Variants: SMAP, one fixed action plan | `./le run configs/tamp_smap.conf --viz`<br>`./le run configs/tamp_one.conf --viz` |
| [ICAPS17](docs/papers/PaperICAPS17.pdf): *Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics* | [Cooperative multi-robot planner](docs/planners/coop.md), Cooperative A* | `./le run configs/coop_icaps17.conf --viz` |
| [JAIR18](docs/papers/PaperJAIR18.pdf): *Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion Planning* | Cooperative planner with SIPP | `./le run configs/coop_sipp.conf --viz` |
| | Cooperative planner with Push and Swap | `./le run configs/coop_pas.conf --viz` |
| | Cooperative planner, 10 Bullet physics cars | `./le run configs/coop_bullet.conf --viz` |
| No paper ([project page](https://withduong.com/research/wp-follow-mp/)) | [Waypoint following inside tubes](docs/planners/follow.md), with a car | `./le run configs/follow.conf --viz` |
| | Waypoint following with a car that pulls 3 trailers | `./le run configs/follow_snake.conf --viz` |
| Karaman and Frazzoli, IJRR 2011 | [RRT*](docs/planners/rrt_star.md), anytime: the path gets shorter until the time limit | `./le run configs/rrt_star.conf --viz` |
| Dolgov et al., 2008 | [Hybrid A*](docs/planners/hybrid_astar.md): a car parks in a space of a parking lot, nose in | `./le run configs/park.conf --viz` |
| | Backed in; parallel, between two parked cars | `./le run configs/park_reverse.conf --viz`<br>`./le run configs/park_parallel.conf --viz` |

The command prints a link, such as `http://localhost:9090/tamp/`. Open it in a browser. Ctrl-C stops the planner; the page stays.

The baselines of the papers are [`rrt`](docs/planners/rrt.md), [`centralized`](docs/planners/centralized.md), [`priority` and `priority_rrt`](docs/planners/priority.md), each with a config in `configs/`. Also: [coordinated expansion](docs/planners/coord.md), [unlabelled planning](docs/planners/gplanner.md) and [the multi-agent search alone](docs/planners/discrete.md). [docs/](docs/README.md) lists every planner's page. [docs/papers/](docs/papers/README.md) shows where each paper is in the code.

## The viewer

The viewer steps through a run one iteration at a time.

- **View**: the scene in 3-D. Drag to turn, right-drag to move, scroll to zoom. **2D** (key T) looks from above.
- **Layers** (left): a switch for each thing drawn. It is also the legend.
- **Details** (right): what the iteration did, in the planner's words, and the run's result.
- **Play bar**: step with ← and → (Shift: 100), play, or drag. Green ticks mark better solutions. **Play solution** drives the robots to their goals.
- **Pause**, **Continue**, **Stop** (top) control a live planner. At the last iteration of a paused planner, → runs one more.

Each robot is drawn as its model: a car, a car with trailers, the TAMP robot with its pick-up arm, or the round robot of RRT*. Parts of a solution driven backwards are dashed. `http://localhost:9090/` lists the runs. Set `LE_VIZ_PORT` to use another port.

A link can open a run at a place: `?solution=end` (the robots at their goals), `?it=500` (iteration 500), `?view=2d`, `?clean` (the drawing alone), `?hide=open,tree` (those layers off, by the names in **Layers**). Example: `http://localhost:9090/park_parallel/?solution=end&view=2d`.

## Use the framework

### Run a planner

```bash
./le run CONFIG.conf --viz [field=value ...]
./le run PLANNER SCENE.conf --viz [field=value ...]
```

```bash
./le run coop configs/scenarios/case1.conf --robots 3 --time 60 --viz
./le run rrt configs/scenarios/case4_one_robot.conf --viz goal_bias=0.2
./le run configs/rrt_star.conf --viz connector.dubins={}   # forward only, with a turning radius
./le run configs/rrt_star.conf --viz --pause-at 100        # pause after iteration 100
./le run configs/hybrid_astar.conf --viz                   # Hybrid A*: a car parks in a lot (also park*.conf)
./le run configs/park_reverse.conf --viz hybrid_astar.reverse=false   # forward only: it cannot back in
./le list                                                  # planners, robots, abstractions, searches
./le describe coop                                         # the fields of a planner or a component
./le run --help                                            # all options
```

- `configs/*.conf` are demos; `configs/scenarios/*.conf` are scenes, to give with a planner.
- `--viz save` records the run without showing it; `--viz rerun` uses the Rerun viewer instead.
- The terminal shows the result only. `--verbose` adds the `LOG(INFO)` messages.
- The exit code is 0 if the planner solves, 2 if not, 1 on an error.

### Saved runs

Each run is saved in `out/runs/<name>/`: config, seed, result, command and trace.

```bash
./le runs                       # list the saved runs
./le view coop_icaps17          # show a saved run
./le again rrt --until 500      # the same run again, iteration for iteration, shown in the viewer
./le again rrt goal_bias=0.2    # the run again with a change
```

`./le again` ignores the time limit, so the run is the same on every computer.

### Debug a planner

An algorithm shows what each iteration did with [`algo/debug_draw.hpp`](le_planners/algo/debug_draw.hpp):

```cpp
namespace debug = le_planners::algo::debug;
debug::Layers({"sample", "neighbourhood"});        // once, before the first iteration
debug::Point("sample", XY(target));                // also Points, Line, Path, Label
debug::Circle("neighbourhood", XY(x_new), radius); // RRT*: the vertices it may rewire
debug::Note("New vertex 12: 2 neighbours rewired.");
debug::Value("rewired", 2);                        // this iteration only
debug::Context("action", "pick up object 0");      // until it is set again
```

Drawings show at the iteration that makes them, each layer with a switch. Without a viewer the calls do nothing; guard work done only for the viewer with `if(debug::Enabled())`. Examples: [`rrt_star.hpp`](le_planners/algo/rrt_star.hpp), and [`tamp_planner.cpp`](le_planners/tamp/tamp_planner.cpp), which shows the task action of each tree extension.

### Make a scene

Open `http://localhost:9090/edit/`. Draw obstacles, add robots (click the start, then the goal), check, save, and run. The editor writes `data/multi_robot/<name>/` and `configs/scenarios/<name>.conf`. It makes multi-robot scenes only.

A parking lot is a text file: rows of spaces, which spaces are free, and the obstacles (walls, islands, trees, pillars, cones, curbs). See [`data/parking/lot.textproto`](data/parking/lot.textproto) and [`parking.proto`](le_planners/proto/parking.proto). A config picks a free space and how to park in it:

```
scene { parking { lot_file: "data/parking/lot.textproto" space: "B6" maneuver: REVERSE_IN } }
```

The car must end inside the space's lines, near its centre and heading. Every solved run reports `Parked`, `BackwardLength` and `DirectionSwitches`.

### Write a config

A config is a protobuf text file ([`run_config.proto`](le_planners/proto/run_config.proto)). Unset fields keep the defaults in the `.proto` files.

```
name: "coop"
termination { max_seconds: 120 }
scene { multi_robot { scene_file: "data/multi_robot/case1/case1.txt" query_file: "data/multi_robot/case1/case1query0.txt" } }

coop {
  robot { car {} }                     # car | snake | bullet_car | disc
  abstraction { prm {} }               # prm | tri
  search { coop_astar { depth: 5 } }   # coop_astar | sipp | pas
  min_steps: 20
}
```

### Add a planner

How the code is laid out, and the rules each layer follows: [docs/architecture.md](docs/architecture.md).

```bash
./le new planner foo
./le test //tests/algo:foo_test
./le run configs/foo.conf --viz
```

This writes the algorithm (`le_planners/algo/foo.hpp`, a tree search to start from), the planner, its config, a demo and a test, and registers them. A new algorithm starts in `Iterate()`.

- The tree hooks (`TreeObserver`, [`algo/tree.hpp`](le_planners/algo/tree.hpp)) send the tree to the viewer, rewiring included. An anytime planner records its best cost in a `CostTrace` ([`algo/anytime.hpp`](le_planners/algo/anytime.hpp)).
- A connector ([`algo/connector.hpp`](le_planners/algo/connector.hpp)) joins two configurations exactly, for optimal planners: straight lines, Dubins or Reeds-Shepp paths.
- For a search over a grid of states, like Hybrid A*: [`algo/best_first.hpp`](le_planners/algo/best_first.hpp) runs A* one expansion at a time and keeps a pose in each node; [`algo/occupancy_grid.hpp`](le_planners/algo/occupancy_grid.hpp) gives a grid and its cost to go, for a heuristic. Start from [`hybrid_astar.hpp`](le_planners/algo/hybrid_astar.hpp); the template is a tree search.
- [`straight_line_planner.cpp`](le_planners/planners/example/straight_line_planner.cpp) shows how to write a planner by hand.
- The algorithms in `le_planners/algo/` need only the standard library and glog: see [`examples/algo_standalone.cpp`](examples/algo_standalone.cpp).

### Compare planners

```bash
./le bench benchmarks/rrt_star.conf
./le bench benchmarks/hybrid_astar.conf        # parking: Hybrid A* against RRT and RRT*
./le bench benchmarks/smoke.conf --planners rrt,eplanner --seeds 5
```

Open `out/bench/<name>/report.html`: success over time, best cost over time (median, 95% band) and path lengths, for each scene. `summary.md`, `runs.csv` and `traces.csv` hold the numbers; the `m:` columns of `runs.csv` hold each planner's own metrics (expansions, cost, `Parked`). The schema is [`bench.proto`](le_planners/proto/bench.proto).

### Record the demos

```bash
./le media park_parallel        # run the demo, then make its GIF, MP4 and picture
./le media                      # every demo in scripts/media/stories.toml
```

The files go to `docs/media/<demo>/`. A GIF shows the search, the path found, the drive and the result, with the run's own numbers; [`stories.toml`](scripts/media/stories.toml) holds each demo's words. A script can drive the viewer the same way, through `window.viewer` in [`le_viewer.html`](scripts/le_viewer.html).

### Build and test

```bash
./le build          # bazel build //...
./le test           # bazel test //...
./le shell          # a shell in the container
./le stop           # stop the container
./le setup          # rebuild the image, after a change to docker/Dockerfile
```

The same seed gives the same run. Build options: `--//:with_rerun=false`, `--//:with_bullet=false`, `--//:with_fast_downward=false`, or `--config=minimal` for all three.
