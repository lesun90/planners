# Status

This document gives the status of le_planners. Use it to start a new work session.
The goal of the next session is to build le_planners, run all tests, and fix all errors.

Written in ASD-STE100 Simplified Technical English.

## 1. Summary

| Item | Status |
|---|---|
| Source code | Complete. |
| Compilation | **Not done.** Nobody compiled the code. |
| Tests | Written. **Not run.** |
| Demos and benchmarks | Written. **Not run.** |
| Docker images | Written. **Not built.** |
| Git | Branch `main`. The history starts in 2015, with one commit for each feature and paper. Remote `origin` is on GitHub. Do not push without approval. |

## 2. Work that is complete

- **Algorithm library** (`le_planners/algo`): 31 header-only files. They use only the C++20 standard library. There is one algorithm in each file.
- **Framework**:
  - geometry, scene, vehicles (`car`, `snake`, `bullet_car`)
  - roadmaps (`prm`, `tri`)
  - multi-agent searches (`coop_astar`, `sipp`, `pas`)
  - 14 planners, including the `straight_line` example
  - TAMP with fast-downward
  - Rerun visualisation
- **Configuration**: Protocol Buffers schemas (`le_planners/proto`) and 19 demo configs (`configs/`).
- **Applications**:
  - `le_demo` runs one planner.
  - `le_tools` makes queries.
  - `le_bench` compares planners.
- **Tests**: 23 GoogleTest files in `tests/algo` and 1 in `tests/bench`.
- **Reproducibility**:
  - The same seed gives the same result.
  - `le_demo` shows a result fingerprint.
  - `scripts/check_reproducible.sh` compares two runs.
- **Nearest neighbours**: GNAT is the default. A linear scan is the reference. Both give the same answers.
- **Docker**: a multi-stage `docker/Dockerfile`, `docker/compose.yaml`, a devcontainer, and scripts in `scripts/`.
- **Documents**: README, CONTRIBUTING, ARCHITECTURE, ALGORITHMS, ADDING_A_PLANNER, BENCHMARKING, DECISIONS, and the papers (`docs/papers`).

## 3. Procedure for the next session

Use an Ubuntu computer with Docker 20.10 or later, at least 8 CPU cores, and 16 GB of memory.

1. Build the Docker images. The first build takes 30 to 60 minutes.
   ```bash
   scripts/docker_build.sh
   ```
2. Open a shell in the `dev` container.
   ```bash
   scripts/docker_dev.sh
   ```
3. Build the core first, without the optional parts.
   ```bash
   bazel build --config=minimal //le_planners/algo/... //tests/... //examples/...
   ```
4. Correct the compilation errors. Section 5 lists the most probable errors.
5. Run the algorithm tests.
   ```bash
   bazel test --config=minimal //tests/...
   ```
6. Build everything, with Rerun, Bullet and fast-downward.
   ```bash
   bazel build //...
   ```
7. Run each demo once. Record the result of each demo in section 4.
   ```bash
   scripts/run_all_demos.sh
   ```
8. Make sure that runs are reproducible.
   ```bash
   scripts/check_reproducible.sh rrt 2000
   scripts/check_reproducible.sh coop 300
   ```
9. Run the benchmark smoke test.
   ```bash
   bazel run -c opt //apps/le_bench -- --bench=benchmarks/smoke.textproto
   ```
10. Update this document. Then commit the changes.

## 4. Verification checklist

Mark each item when it is correct.

**Build**
- [ ] `bazel build --config=minimal //...` passes.
- [ ] `bazel build //...` passes (Rerun, Bullet and fast-downward on).
- [ ] The `runtime` Docker image builds.

**Tests**
- [ ] All tests in `tests/algo` pass.
- [ ] `random_test.PortableAcrossStandardLibraries` passes. If it fails, correct `random.hpp`. Do not change the numbers in the test.
- [ ] `gnat_test.SameAnswersAsLinearScan` passes.
- [ ] `rrt_test.SameSeedSameTreeWithEitherNearestNeighborBackend` passes.
- [ ] `rrt_test.TimeLimitedRunCanBeReplayed` passes.
- [ ] `tests/bench:stats_test` passes.

**Demos** (`scripts/docker_demo.sh <name>`)
- [ ] Single robot: `rrt`, `eplanner`, `follow`, `follow_snake`, `straight_line`
- [ ] Cooperative: `coop`, `coop_icaps17`, `coop_sipp`, `coop_pas`, `coop_bullet`
- [ ] Other teams: `coord`, `priority`, `priority_rrt`, `centralized`, `gplanner`, `discrete`
- [ ] TAMP: `tamp`, `tamp_smap`, `tamp_one`
- [ ] Rerun shows the scene, the tree and the solution (`--viz=connect` and `--viz=save`).

**Tools**
- [ ] `check_reproducible.sh` reports the same fingerprint two times.
- [ ] `le_bench` writes `runs.csv`, `summary.csv` and `summary.md`.
- [ ] `scripts/plot_bench.py` makes the plots. This script is already tested with sample data.
- [ ] `le_tools generate-queries` writes valid query files.

## 5. Probable build errors

Correct these items in this sequence.

| # | Item | Problem | Correction |
|---|---|---|---|
| 1 | `MODULE.bazel` versions | The versions of protobuf 29.3, glog 0.7.1, gflags 2.2.2, googletest 1.15.2 and boost.graph 1.83.0.bcr.1 are not verified. | Use the versions that the Bazel Central Registry has. |
| 2 | `hedron_compile_commands` | The commit is not verified. | Remove it from `MODULE.bazel` if it fails. It is only for clangd. |
| 3 | `le_planners/io/loaders.cpp`, `ErrorCollector::RecordError` | The signature can be different in your protobuf version. | Change the parameter types, or remove the collector. |
| 4 | `third_party/triangle/triangle.cpp` | Old C code compiled as C++20. | Add `-fpermissive` to the copts of this target only. |
| 5 | `third_party/pas` | Old C++ code (for example, `std::binary_function`). | Use `-std=c++17` for this target only. |
| 6 | `le_planners/robots/bullet_car.cpp` | Bullet 3.x header names. | Check the include path in `bazel/bullet.BUILD` (`/usr/include/bullet`). |
| 7 | Designated initialisers | The field order must agree with the declaration order. | Change the order in the initialiser. |
| 8 | `le_planners/algo` templates | Template errors show only when a test or an adapter uses the template. | Start with `cooperative_planner.hpp`, `coordinated_planner.hpp` and `unlabeled_planner.hpp`. |
| 9 | `le_planners/io/paths.cpp`, runfiles | `@bazel_tools//tools/cpp/runfiles` can be deprecated in new rules_cc. | Use `@rules_cc//cc/runfiles` (namespace `rules_cc::cc::runfiles`). |
| 10 | Rerun 0.22.1 | Version 0.23 and later use `connect_grpc`, not `connect_tcp`. The link order of the `/opt/rerun/lib/*.a` files can be incorrect. | Change one line in `le_planners/viz/rerun_listener.cpp`. List the archives in `bazel/rerun_sdk.BUILD`. Use `--config=norerun` to continue without Rerun. |
| 11 | fast-downward `release-24.06.1` | The tag is not verified. | Use a recent release that accepts `--plan-file`. |
| 12 | `le_bench` cannot find `le_demo` | The runfiles path or `$PATH` is not correct. | Use `--le_demo=<path>`. If a log shows "file not found", set `LE_DATA_DIR`. |

**Docker and network**
- The Rerun viewer on the host must have version 0.22.1 (`pip install rerun-sdk==0.22.1`).
- The viewer uses port 9876. A firewall can stop the connection from the container.
- The `rerun-sdk` stage builds Arrow. This takes 10 to 20 minutes.

**Slow or unstable tests**
- The team-planner tests run real planners with a 60-second limit.
- If a test fails, first find the cause: the time limit or a logic error.
- If the cause is the time limit, make the goal larger or increase the limit.

## 6. Open questions in the planners

The code has these behaviours. Each one has a `Note:` comment in the code. Examine them after the build passes.

| Location | Behaviour | Question |
|---|---|---|
| `le_planners/algo/robot_agent.hpp` | The stop flags are never cleared. After a robot stops one time, it always steers to stop. | Must the flags reset at each extension? |
| `le_planners/algo/sipp.hpp` | A wait ends at the start of the safe interval. | Must a wait end at the end of the interval? |
| `le_planners/algo/follow_reserved.hpp` | The tube test uses `radius(w1) * radius(w2)`. | Is the product of the radii correct? |
| `le_planners/algo/priority_planner.hpp` | `reserve_clearance` is 4. The RRT variant uses 5. | Must the two variants use the same value? |
| `le_planners/algo/roadmap.hpp` | The minimum clearance between parallel edges is a fixed value of 5. | Make it an option? |
| `le_planners/robots/bullet_car.cpp`, `GetCfg` | The heading comes from the velocity, not from the chassis. At rest, the heading is not defined. | Use the chassis yaw? |
| `le_planners/robots/bullet_car.cpp`, steering | The steering change is clamped to the step value, then added to the current steering. | Is this the correct rate limit? |
| `le_planners/tamp/tamp_planner.cpp` | A pick-up target can use the object polygon at its initial pose. | Use the current pose of the object? |
| `gplanner` | This planner is experimental. It solves a different problem: any robot can go to any goal. | Validate it before you compare it with other planners. |

## 7. Planned work: AI support (MCP)

Goal: an AI assistant can make, build, run and compare new planners.
Start this work after the build and the tests pass (section 3). Do the steps in this sequence.

1. **Instructions for AI assistants.**
   - Write `CLAUDE.md` from `CONTRIBUTING.md`. Include the build and test commands. Tell the assistant to read this document first.
   - Write an "add a planner" skill from `docs/ADDING_A_PLANNER.md`. The skill makes the planner file, the options message, the config and the test.
2. **Output that a program can read.**
   - `le_demo --list_components --json`: write the registry and the default options of each component.
   - `le_demo --dump=<file>`: write the tree and the solution to a file.
   - `le_demo` and `le_bench` also write their results as JSON.
   - `le_bench` adds a pairwise significance test (Mann-Whitney) to the summary.
3. **MCP server** in `le_planners/mcp/`.
   - Use Python and the official `mcp` SDK. Put one tool in each file.
   - The server is a thin wrapper. It calls `bazel`, `le_demo` and `le_bench`. Do not change the C++ core for MCP.
   - The server runs in the `dev` container (`docker compose run --rm mcp`).

   | Tool | Input | Output |
   |---|---|---|
   | `list_components` | none | Planners, robots, abstractions, searches, and their default options |
   | `describe_options` | component name | The options message from the `.proto` file |
   | `validate_config` | config text | OK, or errors with line numbers |
   | `build` | target | OK, or compiler errors as file, line, message |
   | `test` | target pattern | Pass or fail for each test, with the failure output |
   | `run_planner` | config, seed, budget | Run result, fingerprint and run ID |
   | `render` | run ID | PNG of the scene, roadmap, tree and solution |
   | `benchmark` | planners, scenes, seeds, budget | Summary and significance test |
   | `replay` | run ID | The same fingerprint, or a difference |

   - Resources: `docs/`, the papers, the scene files and `CONTRIBUTING.md`.
   - Prompts: `new_planner(idea)` and `improve_planner(name, benchmark)`.
4. **Discovery loop** (research). The assistant proposes a planner variant. The harness benchmarks it and keeps the best variants.
   - Use different scenes to tune and to test. This prevents overfitting.
   - Give each proposal a fixed budget. Run everything in Docker, with the time limit and the watchdog.

Status: planned. No part is written.

## 8. Decisions for the owner

- **Git history.** Done. `main` has one commit for each feature and paper, from 2015. The old branches are deleted.
- **Paper PDFs.** Kept in `docs/papers` (16 MB).
