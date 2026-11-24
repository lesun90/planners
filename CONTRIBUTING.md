# Contributing to le_planners

These rules keep le_planners consistent. The reasons behind them are in [docs/DECISIONS.md](docs/DECISIONS.md). For a walk-through of adding a planner, see [docs/ADDING_A_PLANNER.md](docs/ADDING_A_PLANNER.md).

## Build

- C++20 and Bazel with Bzlmod (`MODULE.bazel`, no `WORKSPACE`). The Bazel version is pinned in `.bazelversion`.
- Warnings are `-Wall -Wextra -Wpedantic`, with no `-fpermissive`. Third-party code turns warnings off through its own `copts`.
- Use one fine-grained `cc_library` per module, with explicit `deps` and `visibility`.
- Any library that self-registers components uses `le_component_library` (`alwayslink = True`), otherwise its registration is silently dropped.
- Optional dependencies sit behind `bool_flag` + `select()`: `//:with_rerun`, `//:with_bullet`, `//:with_fast_downward`. The core never depends on them.
- Everything builds and runs in Docker (`scripts/docker_dev.sh`).

## Algorithms (`le_planners/algo`)

- Header-only, and **C++20 standard library only**. No scene, simulator, registry, protobuf, Rerun, Bullet or Boost.
- Each algorithm is a function or class template constrained by small concepts. Callers plug in their own types or lambdas.
- Inject the RNG and the termination condition. Return plain value types. No global state.
- **One algorithm per header.** Shared types go in small dedicated headers.
- When an algorithm comes from a paper, cite it in the header comment with its tag from [docs/papers/README.md](docs/papers/README.md), for example `[ICAPS17]`, and add it to the table there.
- Framework planners (`le_planners/planners/*.cpp`) are thin adapters, one per file, that bind scenes, vehicles and roadmaps to these templates.

## Reproducibility

The same seed and config must give the identical result.
- All randomness comes from the injected, seeded RNG. No global RNG, no clock or `std::random_device` seeding. No component (for example an index or a cache) may draw from the planner's RNG as a side effect.
- Use the helpers in `le_planners/algo/random.hpp`, not `std::*_distribution`, `std::generate_canonical` or `std::shuffle`, whose results are implementation-defined.
- No algorithmic decision may depend on wall-clock time. Bound internal loops by iterations or rounds. Only the run's overall time limit may stop a run, and it is replayable through `TerminationReport`.
- Iterate only ordered containers when the order affects output.
- Check with `scripts/check_reproducible.sh <config>`.

## Configuration

- Use Protocol Buffers, not string maps or YAML. Schemas live in `le_planners/proto/` (proto3, `optional` scalars), and configs are text format (`configs/*.textproto`).
- Each component has its **own options message**, delivered as `google.protobuf.Any`. Adding a component never edits a central `oneof` or enum.
- Defaults live in code. Merge the user's message on top with `ResolveOptions`, then convert it to the plain `algo` option struct.

## Code style

- Types **and functions/methods** are `PascalCase`. Private members are `snake_case_`, constants are `kConstant`, and plain-struct fields are `snake_case`. Vendored code keeps its upstream style.
- `.clang-format` and `.clang-tidy` are at the root.
- RAII everywhere. `std::unique_ptr` owns; references or `T*` are non-owning. No naked `new`/`delete`, `NULL`, `FILE*`, `strcpy` or `sprintf`.
- Use `std::span`, `std::optional`, `enum class`, `constexpr` and `[[nodiscard]]`, and return values rather than out-parameters.
- Visualisation goes only through `PlannerListener`. Planners skip that work when no listener is attached.
- Log with glog. Apps parse flags with gflags.

## Tests and benchmarks

- Every algorithm has a GoogleTest file in `tests/algo/<name>_test.cpp`, written as a **usage example** first and a check second.
- To compare planners, use `le_bench` with a benchmark in `benchmarks/` (see [docs/BENCHMARKING.md](docs/BENCHMARKING.md)). It gives every planner the same budget, and failed runs count at the time limit.
- Record design choices in [docs/DECISIONS.md](docs/DECISIONS.md) and status, checks and open questions in [docs/STATUS.md](docs/STATUS.md).
