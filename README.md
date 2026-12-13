# le_planners: Motion Planning Framework

Sampling-based motion planners for single robots, cooperative robot teams, and task-and-motion planning, in one modern C++20 framework:

- **A reusable algorithm library** (`le_planners/algo`): header-only, standard library only, one algorithm per header, each with a GoogleTest usage example.
- **A pluggable framework**: planners, vehicles, abstractions and multi-agent searches are self-registering components, selected from a typed Protocol Buffers config.
- **Reproducible runs** and a **benchmark tool** for comparing planners.
- **Rerun visualisation**, **Bazel** build, **everything in Docker**.

## Papers

The research planners come from these papers (PDFs and the mapping to the code are in [docs/papers/](docs/papers/README.md); more at <https://withduong.com/research/>):

| Tag | Paper | Planners |
|---|---|---|
| [IROS14] | [*Guiding Sampling-Based Tree Search for Motion Planning with Dynamics via Probabilistic Roadmap Abstractions.*](docs/papers/le2014.pdf) IROS 2014 | `eplanner` |
| [JETAI16] | [*Interactive Search for Action and Motion Planning with Dynamics.*](docs/papers/PaperJETAI16.pdf) JETAI 28, 2016 | `tamp`, `tamp_smap`, `tamp_one` |
| [ICAPS17] | [*Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics.*](docs/papers/PaperICAPS17.pdf) ICAPS 2017 | `coop`, `coop_icaps17` |
| [JAIR18] | [*Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion Planning.*](docs/papers/PaperJAIR18.pdf) JAIR 63, 2018 | `coop` with `coop_astar`, `sipp`, `pas`; `coop_bullet` |

## Quick start

You need **Docker**, nothing else.

```bash
./le run configs/coop.conf --robots 3 --viz
```

The first command builds the development image, which takes a while; it happens once. The command prints a link:

```
viewer:  http://localhost:9090/coop/
status:      solved
finished; the viewer stays open at http://localhost:9090/coop/
Ctrl-C to quit.
```

Open the link in a browser. The page has two 3-D panels: **Search** shows the roadmap and the planner's tree growing while it runs, **Solution** shows the robots. When planning ends, the robots drive along the solution paths to their goals (`--step-seconds` sets the speed; the terminal shows the link again, and a Ctrl-C skips to the end). The page stays open until you press Ctrl-C. A Ctrl-C during planning stops the planner and keeps the page; the next one closes it. Each run has its own link, so several can be open at once; <http://localhost:9090/> lists them.

## The `./le` command

Work on the code, then run it: `./le` builds what changed (seconds) and runs it.

```bash
./le run CONFIG.conf [options] [field=value ...]
./le run PLANNER SCENE.conf [options] [field=value ...]

./le run configs/coop.conf --robots 3 --time 60                  # the coop demo, 3 robots, 60 s budget
./le run rrt configs/scenarios/case4_one_robot.conf goal_bias=0.2 --viz   # a planner on a scene; watch it
./le run coop configs/scenarios/sceneA.conf --search sipp --viz save      # another search; record out/coop_sceneA.rrd
./le view out/coop_sceneA.rrd                                    # show a recording in the browser
./le run configs/coop.conf search.coop_astar.depth=3 --print-config   # the config after the changes, don't run
./le list                                            # planners, robots, abstractions, searches
./le describe coop                                   # the fields of a planner or component
./le build | ./le test                               # Bazel build and tests (default //...)
./le shell                                           # a shell in the container, sources at /workspace
./le stop                                            # stop the background container
```

- **CONFIG** is a run config: a `.conf` file in protobuf text format (schema: [`le_planners/proto/run_config.proto`](le_planners/proto/run_config.proto)). [`configs/`](configs) holds one demo per planner. [`configs/scenarios/`](configs/scenarios) holds scenes only (`case1`, `case2`, `case4_one_robot`, `sceneA`, `follow`, `tamp_2x2`); give those a **PLANNER**. File paths inside a config are relative to the repository root.
- **Options**: `--seed`, `--time`, `--max-iterations`, `--deterministic`, `--robots N`, `--search`, `--abstraction`, `--robot`, `--viz [web|save]`, `--step-seconds`, `--name`, `--result NAME` (writes `out/NAME`), `--no-build`. `./le run --help` lists them all.
- **`field=value`** changes one config field, with the path as in the file: `coop.min_steps=30`, `coop.search.sipp={}` (select a component), `coop.robot.car.max_velocity=6`, `termination.max_seconds=30`. A name that is not a `RunConfig` field belongs to the planner, so `min_steps=30` and `search.sipp={}` work too. The value is protobuf text format; strings need no quotes. Wrong names are errors that list the valid fields.
- Exit code: 0 solved, 2 not solved, 1 error.

`./le` works in one background container (the `workspace` service in `docker/compose.yaml`), so Bazel stays warm and a run starts in well under a second when nothing changed. Edit the code on the host as usual; the container sees this checkout. After a change to `docker/Dockerfile`, run `./le setup`. To use another port than 9090, set `LE_VIZ_PORT`. On a remote machine, forward the port: `ssh -L 9090:localhost:9090 host`.

VS Code users can choose **Reopen in Container** (`.devcontainer/`): it attaches to the same container.

### Without the background container

The runtime image (`le_planners:runtime`, built by `scripts/docker_build.sh`) holds only the binaries, configs and data. The demo scripts use it: `scripts/docker_demo.sh <config>` runs one demo, `scripts/run_all_demos.sh` runs them all and records each to `out/`, and `scripts/check_reproducible.sh` checks that a run repeats exactly. To stream to a Rerun viewer on the host instead of the browser, install it at the same version as the SDK (`pip install rerun-sdk==0.22.1`), start `rerun`, and pass `--viz=connect`.

## Planner catalogue

| Planner | What | Demo |
|---|---|---|
| `rrt` | kinodynamic RRT | `./le run configs/rrt.conf` |
| `eplanner` | abstraction-guided tree expansion | `./le run configs/eplanner.conf` |
| `follow` | waypoint following inside tubes | `configs/follow.conf` (car), `configs/follow_snake.conf` (3 trailers) |
| `coop` | **cooperative multi-robot (ICAPS'17)** | `configs/coop.conf`; also `coop_icaps17`, `coop_sipp`, `coop_pas`, `coop_bullet` |
| `coord` | decoupled coordination along multi-agent paths | `configs/coord.conf` |
| `priority` | prioritised planning, guided tree | `configs/priority.conf` |
| `priority_rrt` | prioritised planning, RRT | `configs/priority_rrt.conf` |
| `centralized` | composite-space RRT baseline | `configs/centralized.conf` |
| `gplanner` | unlabelled (any robot, any goal), experimental | `configs/gplanner.conf` |
| `discrete` | discrete multi-agent paths only | `configs/discrete.conf` |
| `tamp`, `tamp_smap`, `tamp_one` | action-and-motion planning (JETAI'16), needs fast-downward (in the image) | `configs/tamp.conf`, `tamp_smap`, `tamp_one` |
| `straight_line` | example: the least a planner needs ([source](le_planners/planners/example/straight_line_planner.cpp)) | `configs/straight_line.conf` |

The other components:

- **Vehicles**: `car` (2nd-order car), `snake` (car with trailers; 0 links is the follow-paper car), `bullet_car` (Bullet raycast vehicle, `--//:with_bullet`).
- **Abstractions**: `prm`, `tri`.
- **Multi-agent searches**: `coop_astar`, `sipp`, `pas`.

## Configuration

A run is one protobuf text file (schema: [`le_planners/proto/run_config.proto`](le_planners/proto/run_config.proto)). The planner's block selects the planner and holds everything it uses: its robot, abstraction and search, and its own fields. `#` starts a comment.

```textproto
name: "coop"
seed: 1
termination { max_seconds: 120 }
scene { multi_robot { scene_file: "data/multi_robot/case1/case1.txt" query_file: "data/multi_robot/case1/case1query0.txt" } }

coop {
  robot { car {} }                       # car | snake | bullet_car
  abstraction { prm {} }                 # prm | tri
  search { coop_astar { depth: 5 } }     # coop_astar | sipp | pas
  min_steps: 20
}
```

Each planner's config message is in its own file, `le_planners/proto/planners/<planner>.proto`; the components' messages are in `le_planners/proto/{robots,abstraction,search}.proto`. Unset fields keep the defaults documented next to each field, and a component left out is the planner's default. `./le describe coop` prints the fields.

Visualisation is not part of the config. `le_demo` takes it as flags: `--viz=none|spawn|connect|save`, `--viz_addr`, `--viz_save`, `--viz_tree_batch`, `--viz_step_seconds`. Its other flags (`--planner`, `--seed`, `--time`, `--max_iterations`, `--deterministic`) and trailing `field=value` arguments change the config (`le_demo --config=configs/coop.conf search.coop_astar.depth=3`). `le_demo --describe=<name>` prints a planner's or component's message; `le_demo --print_config` prints the config after all changes.

## Comparing planners

`le_bench` runs planners × scenes × seeds under one budget, each run in its own process, and ranks the planners by success rate and median time:

```bash
bazel run -c opt //apps/le_bench -- --bench=benchmarks/multi_robot.conf --planners=coop,coord --seeds=5
python3 scripts/plot_bench.py out/bench/multi_robot      # plots (host, needs matplotlib)
```

Results go to `out/bench/<name>/`: `runs.csv` (one row per run), `summary.csv` and `summary.md`. The benchmark schema is [`le_planners/proto/bench.proto`](le_planners/proto/bench.proto).

## Reproducible runs

The same seed gives the same run: there is no global or clock-seeded randomness, and the random helpers give the same numbers on every standard library. Every run prints its `seed`, `iterations` and a `fingerprint` (a hash of every output state):

```bash
bazel run //apps/le_demo -- --config=configs/rrt.conf --seed=3 --max_iterations=5000 --deterministic
scripts/check_reproducible.sh rrt 5000     # runs it twice, compares fingerprints
```

The time limit is the one source of variation: where it cuts a run depends on machine speed. A run that solves before the limit is reproducible anyway. If the limit stops a run, `le_demo` prints the exact replay command (`--seed=S --max_iterations=N --deterministic`).

## Using the algorithms in your own project

```cpp
#include "le_planners/algo/rrt.hpp"      // only the C++20 standard library underneath
```

See [`examples/algo_standalone.cpp`](examples/algo_standalone.cpp) and `tests/algo/*_test.cpp`: one example per algorithm.

## Build options

| Option | Effect |
|---|---|
| `--config=release` / `debug` / `asan` | optimisation / debugging / sanitisers |
| `--//:with_rerun=false` (`--config=norerun`) | no Rerun dependency |
| `--//:with_bullet=false` | no Bullet vehicle |
| `--//:with_fast_downward=false` | no TAMP planners |
| `--config=minimal` | all three off |

## Documentation

- [docs/papers/](docs/papers/README.md): the papers, and where each lives in the code
- [`le_planners/viz/rerun_listener.hpp`](le_planners/viz/rerun_listener.hpp): what the viewer shows (Rerun entity paths)
