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

## Quick start (Docker)

On the host you need **Docker** and, to watch runs live, the **Rerun viewer** (`pip install rerun-sdk==0.22.1`, then run `rerun`).

```bash
scripts/docker_build.sh                  # build the dev and runtime images (first time: long)
rerun &                                  # viewer on the host, listening on port 9876
scripts/docker_demo.sh rrt               # run configs/rrt.textproto, stream to the viewer
scripts/docker_demo.sh coop --viz=save   # or record out/coop.rrd, then: rerun out/coop.rrd
scripts/run_all_demos.sh                 # every demo, recordings in out/
```

To develop inside the container:

```bash
scripts/docker_dev.sh                    # shell with Bazel, sources mounted at /workspace
bazel build //...
bazel test //tests/...
bazel run //apps/le_demo -- --config=configs/coop.textproto --viz=connect
bazel run //apps/le_demo -- --list
```

VS Code users can choose **Reopen in Container** instead (`.devcontainer/`).

The container reaches the host viewer through `host.docker.internal:9876` (the `LE_RERUN_ADDR` variable). `--viz=spawn` doesn't work inside a container; use `connect` or `save` there.

## Planner catalogue

| Planner | What | Demo |
|---|---|---|
| `rrt` | kinodynamic RRT | `scripts/docker_demo.sh rrt` |
| `eplanner` | abstraction-guided tree expansion | `scripts/docker_demo.sh eplanner` |
| `follow` | waypoint following inside tubes | `scripts/docker_demo.sh follow` (car), `follow_snake` (3 trailers) |
| `coop` | **cooperative multi-robot (ICAPS'17)** | `coop`, `coop_icaps17`, `coop_sipp`, `coop_pas`, `coop_bullet` |
| `coord` | decoupled coordination along multi-agent paths | `scripts/docker_demo.sh coord` |
| `priority` | prioritised planning, guided tree | `scripts/docker_demo.sh priority` |
| `priority_rrt` | prioritised planning, RRT | `scripts/docker_demo.sh priority_rrt` |
| `centralized` | composite-space RRT baseline | `scripts/docker_demo.sh centralized` |
| `gplanner` | unlabelled (any robot, any goal), experimental | `scripts/docker_demo.sh gplanner` |
| `discrete` | discrete multi-agent paths only | `scripts/docker_demo.sh discrete` |
| `tamp`, `tamp_smap`, `tamp_one` | action-and-motion planning (JETAI'16), needs fast-downward (in the image) | `scripts/docker_demo.sh tamp` |
| `straight_line` | example from [ADDING_A_PLANNER](docs/ADDING_A_PLANNER.md) | `scripts/docker_demo.sh straight_line` |

The other components:

- **Vehicles**: `car` (2nd-order car), `snake` (car with trailers; 0 links is the follow-paper car), `bullet_car` (Bullet raycast vehicle, `--//:with_bullet`).
- **Abstractions**: `prm`, `tri`.
- **Multi-agent searches**: `coop_astar`, `sipp`, `pas`.

## Configuration

A run is one protobuf text file (schema: [`le_planners/proto/run_config.proto`](le_planners/proto/run_config.proto)):

```textproto
seed: 1
termination { max_seconds: 120 }
scene { multi_robot { scene_file: "data/multi_robot/case1/case1.txt" query_file: "data/multi_robot/case1/case1query0.txt" } }
planner { type: "coop" }
abstraction { type: "prm" }
search { type: "coop_astar" options { [type.googleapis.com/le_planners.config.CoopAStarOptions] { depth: 5 } } }
robot { type: "car" }
viz { mode: "connect" }
```

Each component's options message is in `le_planners/proto/{planners,robots,abstraction,search}.proto`. Unset fields keep the defaults documented next to each field.

Command-line flags (`--planner`, `--seed`, `--time`, `--max_iterations`, `--deterministic`, `--viz`, `--viz_addr`, `--viz_save`) override the config.

## Comparing planners

`le_bench` runs planners × scenes × seeds under one budget, each run in its own process, and ranks the planners by success rate and median time:

```bash
bazel run -c opt //apps/le_bench -- --bench=benchmarks/multi_robot.textproto --planners=coop,coord --seeds=5
python3 scripts/plot_bench.py out/bench/multi_robot      # plots (host, needs matplotlib)
```

See [docs/BENCHMARKING.md](docs/BENCHMARKING.md).

## Reproducible runs

The same seed gives the same run: there is no global or clock-seeded randomness, and the random helpers give the same numbers on every standard library. Every run prints its `seed`, `iterations` and a `fingerprint` (a hash of every output state):

```bash
bazel run //apps/le_demo -- --config=configs/rrt.textproto --seed=3 --max_iterations=5000 --deterministic
scripts/check_reproducible.sh rrt 5000     # runs it twice, compares fingerprints
```

The time limit is the one source of variation: where it cuts a run depends on machine speed. A run that solves before the limit is reproducible anyway. If the limit stops a run, `le_demo` prints the exact replay command (`--seed=S --max_iterations=N --deterministic`). See [docs/DECISIONS.md](docs/DECISIONS.md#reproducibility).

## Using the algorithms in your own project

```cpp
#include "le_planners/algo/rrt.hpp"      // only the C++20 standard library underneath
```

See [docs/ALGORITHMS.md](docs/ALGORITHMS.md), [`examples/algo_standalone.cpp`](examples/algo_standalone.cpp), and `tests/algo/*_test.cpp`: one example per algorithm.

## Build options

| Option | Effect |
|---|---|
| `--config=release` / `debug` / `asan` | optimisation / debugging / sanitisers |
| `--//:with_rerun=false` (`--config=norerun`) | no Rerun dependency |
| `--//:with_bullet=false` | no Bullet vehicle |
| `--//:with_fast_downward=false` | no TAMP planners |
| `--config=minimal` | all three off |

## Documentation

- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): layers, registration, config, Rerun entity paths
- [docs/ALGORITHMS.md](docs/ALGORITHMS.md): algorithm catalogue
- [docs/ADDING_A_PLANNER.md](docs/ADDING_A_PLANNER.md): add a planner in 3 steps
- [docs/BENCHMARKING.md](docs/BENCHMARKING.md): compare planners with `le_bench`
- [docs/DECISIONS.md](docs/DECISIONS.md): design decisions
- [docs/papers/](docs/papers/README.md): the papers, and where each lives in the code
- [CONTRIBUTING.md](CONTRIBUTING.md): engineering rules for new code
- [docs/STATUS.md](docs/STATUS.md): project status, what to verify, probable build errors, open questions
