# le_planners: motion planning with dynamics in C++

Sampling-based and search-based motion planners for robots with dynamics, in C++20 with Bazel and Docker: kinodynamic RRT and RRT*, HSL-RRT* for on-road driving, Hybrid A* for car parking, multi-robot motion planning, and task and motion planning. Six of the planners implement the algorithms of six published papers. You can watch every run in the browser, one iteration at a time.

<p align="center">
  <img src="docs/media/mosaic.gif" width="960" alt="Six planners at work: eplanner guides a car with 3 trailers along a roadmap; 10 Bullet physics cars plan in one cooperative tree; a robot carries objects between rooms; Hybrid A* parks a car between two parked cars; HSL-RRT* pulls a car over into a gap between parked cars; a car follows waypoints inside tubes through a maze">
</p>

## Try it

You need only Docker.

```bash
git clone https://github.com/lesun90/planners.git && cd planners
./le run configs/coop_icaps17.conf --viz
```

The first command builds the Docker image, which takes some minutes one time. The command prints a link, such as `http://localhost:9090/coop_icaps17/`. Open it in a browser. Ctrl-C stops the planner; the page stays.

## Planners: RRT, RRT*, Hybrid A*, multi-robot, task and motion planning

| | Planner | What it plans | Paper | Run it |
|---|---|---|---|---|
| <img src="docs/media/eplanner/eplanner.png" width="180" alt="eplanner: a roadmap covers the scene and a car with 3 trailers drives to the goal"> | [eplanner](docs/planners/eplanner.md) | One robot with dynamics: a motion tree guided by a roadmap abstraction | [IROS14](docs/papers/le2014.pdf) | `./le run configs/eplanner.conf --viz` |
| <img src="docs/media/tamp/tamp.png" width="180" alt="INTERACT: the robot's path through six rooms as it moves four objects"> | [INTERACT](docs/planners/tamp.md) | Task and motion planning: a robot moves objects between rooms. Variants: SMAP, one fixed action plan | [JETAI16](docs/papers/PaperJETAI16.pdf) | `./le run configs/tamp.conf --viz`<br>`./le run configs/tamp_smap.conf --viz`<br>`./le run configs/tamp_one.conf --viz` |
| <img src="docs/media/coop/coop.png" width="180" alt="The cooperative planner: three cars reach their goals along one joint tree"> | [cooperative planner](docs/planners/coop.md) | Multi-robot motion planning with dynamics: one tree for the team, along multi-agent routes (Cooperative A*, SIPP, Push and Swap); 10 Bullet physics cars | [ICAPS17](docs/papers/PaperICAPS17.pdf) (Best Robotics Paper), [JAIR18](docs/papers/PaperJAIR18.pdf) | `./le run configs/coop_icaps17.conf --viz`<br>`./le run configs/coop_sipp.conf --viz`<br>`./le run configs/coop_pas.conf --viz`<br>`./le run configs/coop_bullet.conf --viz` |
| <img src="docs/media/coord/coord.png" width="180" alt="Coordinated expansion: robots take turns along their routes"> | [coordinated expansion](docs/planners/coord.md) | A team: robots take turns along multi-agent routes | [RA-L19](https://doi.org/10.1109/LRA.2019.2898087) | `./le run configs/coord.conf --viz` |
| <img src="docs/media/follow/follow.png" width="180" alt="Waypoint following: a car stays inside the tubes around 11 waypoints in a maze"> | [waypoint following](docs/planners/follow.md) | One robot inside tubes around waypoints: a car, or a car that pulls 3 trailers | [RA-L19](https://doi.org/10.1109/LRA.2019.2898087) | `./le run configs/follow.conf --viz`<br>`./le run configs/follow_snake.conf --viz` |
| <img src="docs/media/hsl_pull_over/hsl_pull_over.png" width="180" alt="HSL-RRT*: the path of a car that passes a stopped car and pulls over into a gap on the shoulder"> | [HSL-RRT*](docs/planners/hsl_rrt_star.md) | On-road: a car drives between obstacles, changes lanes, pulls over and pulls out; each planning cycle starts from the last solution | [IECON19](docs/papers/le2019.pdf) | `./le run configs/hsl_pull_over.conf --viz`<br>`./le run configs/hsl_pull_out.conf --viz`<br>`./le run configs/hsl_lane_change.conf --viz`<br>`./le run configs/hsl_rrt_star.conf --viz` |
| <img src="docs/media/park_parallel/park_parallel.png" width="180" alt="Hybrid A*: the expansions over a parking lot, and the path of a car that parks between two parked cars"> | [Hybrid A*](docs/planners/hybrid_astar.md) | A car parks in a space of a parking lot: nose in, backed in, parallel between two parked cars | Dolgov et al., 2008 | `./le run configs/park.conf --viz`<br>`./le run configs/park_reverse.conf --viz`<br>`./le run configs/park_parallel.conf --viz` |
| <img src="docs/media/rrt_star/rrt_star.png" width="180" alt="RRT*: the rewired tree and the shortest path found"> | [RRT*](docs/planners/rrt_star.md) | One robot; anytime: the path gets shorter until the time limit | Karaman and Frazzoli, IJRR 2011 | `./le run configs/rrt_star.conf --viz` |
| <img src="docs/media/rrt/rrt.png" width="180" alt="RRT: a tree of the car's motions reaches the goal"> | [RRT](docs/planners/rrt.md) | One robot with dynamics; the baseline of the papers | LaValle and Kuffner, IJRR 2001 | `./le run configs/rrt.conf --viz` |
| <img src="docs/media/priority/priority.png" width="180" alt="Prioritised planning: one robot at a time"> | [prioritised](docs/planners/priority.md) | A team, one robot at a time; a baseline of the papers | [ICAPS17](docs/papers/PaperICAPS17.pdf), [JAIR18](docs/papers/PaperJAIR18.pdf) | `./le run configs/priority.conf --viz`<br>`./le run configs/priority_rrt.conf --viz` |
| <img src="docs/media/centralized/centralized.png" width="180" alt="Centralized: an RRT in the joint state of the team"> | [centralized](docs/planners/centralized.md) | A team as one robot: an RRT in the joint state; a baseline of the papers | [ICAPS17](docs/papers/PaperICAPS17.pdf), [JAIR18](docs/papers/PaperJAIR18.pdf) | `./le run configs/centralized.conf --viz` |
| <img src="docs/media/gplanner/gplanner.png" width="180" alt="gplanner: any robot may take any goal"> | [gplanner](docs/planners/gplanner.md) | Unlabelled planning: a team, any robot may take any goal (experimental) | | `./le run configs/gplanner.conf --viz` |
| <img src="docs/media/discrete/discrete.png" width="180" alt="discrete: multi-agent routes on the roadmap"> | [discrete](docs/planners/discrete.md) | Multi-agent routes on the roadmap alone, no motions | | `./le run configs/discrete.conf --viz` |

Each planner's page has its GIF, how it works with links into the code, its paper mapped to the functions that implement it, its configuration and its limits. [docs/](docs/README.md) lists them all. [docs/papers/](docs/papers/README.md) shows where each paper is in the code.

## How the code is built

The algorithms in [`le_planners/algo/`](le_planners/algo/) are C++20 templates over a robot concept, with no dependency but the standard library and glog ([`examples/algo_standalone.cpp`](examples/algo_standalone.cpp)). Every planner implements one interface, `Planner::Solve` ([`planning/planner.hpp`](le_planners/planning/planner.hpp)). The same seed gives the same run, and each run prints a fingerprint of its result. [docs/architecture.md](docs/architecture.md) shows the layers, drawn from `bazel query` by a script that also checks the rules between them.

## The viewer: watch a planner iteration by iteration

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
./le run configs/hsl_rrt_star.conf --viz hsl_rrt_star.use_history=false   # each cycle plans from nothing
./le list                                                  # planners, robots, abstractions, searches
./le describe coop                                         # the fields of a planner or a component
./le run --help                                            # all options
```

- `configs/*.conf` are demos; `configs/scenarios/*.conf` are scenes, to give with a planner.
- `--viz save` records the run without showing it; `--viz rerun` uses the Rerun viewer instead.
- The terminal shows the result only. `--verbose` adds the `LOG(INFO)` messages.
- The exit code is 0 if the planner solves, 2 if not, 1 on an error.

### Saved runs: the same run again

Each run is saved in `out/runs/<name>/`: config, seed, result, command and trace.

```bash
./le runs                       # list the saved runs
./le view coop_icaps17          # show a saved run
./le again rrt --until 500      # the same run again, iteration for iteration, shown in the viewer
./le again rrt goal_bias=0.2    # the run again with a change
```

`./le again` ignores the time limit, so the run is the same on every computer. [`scripts/check_reproducible.sh`](scripts/check_reproducible.sh) runs a demo twice and compares the fingerprints.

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

A road is a text file too: its curvature, its lanes, and the cars and obstacles on it. See [`data/road/`](data/road/) and [`road.proto`](le_planners/proto/road.proto).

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
- [docs/architecture.md](docs/architecture.md) shows where each part goes, and the rules between the layers.

### Compare planners: benchmarks

```bash
./le bench benchmarks/rrt_star.conf
./le bench benchmarks/hybrid_astar.conf        # parking: Hybrid A* against RRT and RRT*
./le bench benchmarks/hsl_rrt_star.conf        # on-road: HSL-RRT* with and without its history
./le bench benchmarks/smoke.conf --planners rrt,eplanner --seeds 5
```

Open `out/bench/<name>/report.html`: success over time, best cost over time (median, 95% band) and path lengths, for each scene. `summary.md`, `runs.csv` and `traces.csv` hold the numbers; the `m:` columns of `runs.csv` hold each planner's own metrics (expansions, cost, `Parked`). The schema is [`bench.proto`](le_planners/proto/bench.proto).

### Record the demos

```bash
./le media park_parallel        # run the demo, then make its GIF, MP4 and picture
./le media                      # every demo in scripts/media/stories.toml
python3 scripts/media/mosaic.py # the mosaic above, and the repository's social preview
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

Build options: `--//:with_rerun=false`, `--//:with_bullet=false`, `--//:with_fast_downward=false`, or `--config=minimal` for all three.

## Papers

- D. Le and E. Plaku. *Guiding Sampling-Based Tree Search for Motion Planning with Dynamics via Probabilistic Roadmap Abstractions.* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2014. [PDF](docs/papers/le2014.pdf), [doi:10.1109/IROS.2014.6942563](https://doi.org/10.1109/IROS.2014.6942563)
- E. Plaku and D. Le. *Interactive Search for Action and Motion Planning with Dynamics.* Journal of Experimental & Theoretical Artificial Intelligence 28(5), pp. 849–869, 2016. [PDF](docs/papers/PaperJETAI16.pdf), [doi:10.1080/0952813X.2016.1146348](https://doi.org/10.1080/0952813X.2016.1146348)
- D. Le and E. Plaku. *Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics.* International Conference on Automated Planning and Scheduling (ICAPS), pp. 513–521, 2017. Best Robotics Paper. [PDF](docs/papers/PaperICAPS17.pdf), [doi:10.1609/icaps.v27i1.13854](https://doi.org/10.1609/icaps.v27i1.13854)
- D. Le and E. Plaku. *Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion Planning.* Journal of Artificial Intelligence Research 63, pp. 361–390, 2018. [PDF](docs/papers/PaperJAIR18.pdf), [doi:10.1613/jair.1.11244](https://doi.org/10.1613/jair.1.11244)
- D. Le and E. Plaku. *Multi-Robot Motion Planning with Dynamics via Coordinated Sampling-Based Expansion Guided by Multi-Agent Search.* IEEE Robotics and Automation Letters 4(2), pp. 1868–1875, 2019. [doi:10.1109/LRA.2019.2898087](https://doi.org/10.1109/LRA.2019.2898087)
- D. Le, Z. Liu, J. Jin, K. Zhang and B. Zhang. *Historical Improvement Optimal Motion Planning with Model Predictive Trajectory Optimization for On-road Autonomous Vehicle.* Annual Conference of the IEEE Industrial Electronics Society (IECON), pp. 5223–5230, 2019. [PDF](docs/papers/le2019.pdf), [doi:10.1109/IECON.2019.8927189](https://doi.org/10.1109/IECON.2019.8927189)

[`CITATION.cff`](CITATION.cff) has these, and how to cite le_planners itself.
