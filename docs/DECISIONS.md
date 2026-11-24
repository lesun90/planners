# Design decisions

Each entry records a design choice, why it was made, and what it affects.

## Structure

**Two layers: a reusable algorithm library and a framework.**
- `le_planners/algo` holds every algorithm as a header-only template. It depends only on the C++20 standard library and is constrained by small concepts (`Vehicle`, `SearchGraph`, `std::uniform_random_bit_generator`). It can be copied into any project.
- The framework (`le_planners/planners`, `le_planners/planning`, ...) adapts scenes, vehicles and roadmaps to those templates.
- The task-and-motion planner is the exception. Its discrete layer (rooms, doors, objects, PDDL) is specific to its problem domain, so it lives in `le_planners/tamp`. It still reuses `algo::AStar` and `algo::PenalizedSelector`.

**One algorithm per file.**
- In `le_planners/algo`, each algorithm has its own header. Shared types live in `tree.hpp`, `team.hpp`, `multi_agent.hpp`, `reservation.hpp` and `geometry2d.hpp`.
- In `le_planners/planners` and `le_planners/planning`, each adapter or multi-agent search has its own `.cpp`.
- Tests follow the same split.

**Package layout.** Each Bazel package `le_planners/<module>/` keeps its headers and sources together (included as `le_planners/algo/rrt.hpp`), instead of separate `include/` and `src/` trees. This is the Bazel idiom and avoids `strip_include_prefix`.

**Self-registering components.**
- Planners, vehicles, abstractions and multi-agent searches register themselves with one macro line.
- Their libraries use `alwayslink = True` (`le_component_library`), so the linker keeps the registration.
- Adding a component never edits a central list.

## Data and state

**Value semantics.** `Cfg = std::array<double, 3>`, and `State = std::vector<double>`. Tree vertices own their state by value, so there is no lifetime management for the caller. The Bullet vehicle serialises its full physics state (chassis transform, velocities, steering, per-wheel dynamics) into a `State`.

**Exact 2-D collision checking.**
- Every scene is 2-D polygon obstacles extruded to a constant height, and the robots are boxes rotated about the z axis. 3-D mesh collision therefore reduces exactly to 2-D polygon tests, so no mesh-collision library is needed.
- Boundary walls are four thin rectangles.
- Ground meshes are not supported. The Bullet simulator uses a flat ground plane with extruded obstacle boxes.

**Nearest neighbours: GNAT, with a linear scan as reference.**
- `algo::Gnat` is the default index for RRT, priority-RRT and the PRM. `algo::LinearScan` is the reference.
- Both return exactly the same answers: the nearest by (distance, key), with ties going to the smallest key. GNAT only prunes on a strict triangle-inequality gap. Switching backends (`nearest_neighbors: NN_LINEAR`) therefore changes speed, never output; `gnat_test` and `rrt_test` check this.
- The GNAT picks pivots with its own fixed-seed generator and never draws from the planner's `Rng`.
- The metric must satisfy the triangle inequality. The vehicles use Euclidean distance over (x, y, θ), which does.

## Reproducibility

The same seed always gives the same run.
- `algo::Rng` is `std::mt19937_64`, seeded from `seed` in the config (default 1) or from `--seed`. Nothing draws from a global RNG, the clock or `std::random_device`.
- The helpers in `random.hpp` use fixed formulas instead of the implementation-defined `std::` distributions and `std::shuffle`. A seed therefore gives the same numbers on libstdc++, libc++ and MSVC, and `random_test` pins reference values.
- No algorithm makes a decision based on the clock. For example, the PRM's connectivity repair is bounded by rounds, not seconds.
- Containers whose iteration order affects output are ordered (`std::map`). Hash maps are used only for lookups.
- `-ffp-contract=off` stops compilers from fusing `a*b+c` differently on x86-64 and arm64.
- **The time limit is the only nondeterministic input.** A run that solves before the limit is fully reproducible. When `max_seconds` (or Ctrl-C) cuts a run short, `le_demo` prints the exact replay command, `--seed=S --max_iterations=N --deterministic`. `--deterministic` (or `termination { deterministic: true }`) ignores the time limit.
- `le_demo` prints a `fingerprint`, a hash of every output state, and `scripts/check_reproducible.sh` runs a config twice and compares the fingerprints.
- Bit-identical results are guaranteed for the same build on the same architecture. Across architectures, `libm` functions (`sin`, `cos`, `atan2`) may differ in the last bit.

**Termination.** Every planner honours `Termination{max_iterations, max_seconds, stop_requested}` and reports a `TerminationReport` (iterations used and the stop reason).

## Configuration

**Protocol Buffers.**
- Schemas live in `le_planners/proto/`. Configs are text format (`configs/*.textproto`), and unknown fields are rejected.
- Each component receives a `google.protobuf.Any` with its own options message, so new components never touch a central schema.
- Defaults are set in code, then the user's message is merged on top. Every scalar is proto3 `optional`, so explicit zeros are honoured.
- `le_algo` stays protobuf-free. Adapters convert the messages into the plain `algo` option structs.
- Scenes stay in simple text files under `data/`, which configs point at.

## Code style

**Naming.**
- Types and functions/methods are `PascalCase`.
- Private members are `snake_case_`, and constants are `kConstant`.
- Plain structs use public `snake_case` fields.
- Vendored code (Triangle, Push and Swap) keeps its upstream style.

**Tests, logging, flags.**
- Every algorithm has a GoogleTest file in `tests/algo/`, written as a usage example first and a check second.
- The framework logs through glog, and the apps parse their command lines with gflags.
- `le_algo` uses none of the three.

## Third-party code

**Triangle** is vendored, compiled with `-DTRILIBRARY -DANSI_DECLARATORS`, and wrapped by `le_planners::geometry::TriangulateWithHoles`.

**Push and Swap** is vendored and built from plain vertex positions and edges (`Graph::setupFromEdges`). It uses Boost.Graph header-only (`@boost.graph` from the BCR).

**Bullet** is optional (`--//:with_bullet`), taken from the system package.

## Tooling

**Visualisation: Rerun.**
- The listener targets the Rerun C++ SDK 0.22.1, built in the Docker `rerun-sdk` stage.
- `spawn` is rejected inside a container. `connect` uses `LE_RERUN_ADDR`, which defaults to `host.docker.internal:9876` in compose.
- There is no `serve` mode: use `save` and open the `.rrd` file.

**Benchmarking: `le_bench`, not Google Benchmark.**
- Planner comparisons need success rates, timeouts and solution quality over many seeds, and a crash must cost only one run. Google Benchmark's model (repeat a deterministic function until its timing is stable) fits none of these.
- `le_bench` runs each run as its own `le_demo --result=<file>` process, interleaves planners per seed, and kills hung runs.
- Failed runs count at the time limit (right-censored) instead of being dropped.
- A benchmark must set its own `termination`, so every planner gets the same budget.

**Docker.** Everything builds and runs in Docker on an Ubuntu host. The `dev` image has Bazel and every dependency, and the `runtime` image has the binaries, configs, data, benchmarks and fast-downward.
