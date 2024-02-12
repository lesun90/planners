# Benchmarking planners (`le_bench`)

`le_bench` compares planners on the same scenes, seeds and budget, and reports which one solves more often and faster.

```bash
# Inside the dev container (scripts/docker_dev.sh); always build optimised:
bazel run -c opt //apps/le_bench -- --bench=benchmarks/smoke.textproto
bazel run -c opt //apps/le_bench -- --bench=benchmarks/multi_robot.textproto --planners=coop,coord --seeds=3

# Or with the runtime image:
scripts/docker_bench.sh smoke

# Plots, on the host (needs matplotlib):
python3 scripts/plot_bench.py out/bench/smoke
```

## Writing a benchmark

A benchmark is a text-format `le_planners.config.BenchConfig` (schema: [`le_planners/proto/bench.proto`](../le_planners/proto/bench.proto)):

```textproto
name: "multi_robot"
seeds { first: 1 count: 10 }          # or: seed_list: [3, 7, 11]
termination { max_seconds: 120 }      # the same budget for every planner (required)

planners { label: "coop"  config: "configs/coop.textproto" }
planners { label: "coord" config: "configs/coord.textproto" }
planners {                            # a variant: same config, another component
  label: "coop_sipp"
  config: "configs/coop.textproto"
  search { type: "sipp" }
}

scenes {                              # omit `scenes` to use each config's own scene
  label: "case1_q0"
  scene { multi_robot { scene_file: "data/multi_robot/case1/case1.txt" query_file: "data/multi_robot/case1/case1query0.txt" } }
}
```

- Each **planner** is an ordinary run config, optionally with its `planner`, `robot`, `abstraction` or `search` replaced. A replacement swaps the whole component, options included, so planner variants such as different options or nearest-neighbour backends are cheap to add.
- Each **scene** replaces the scene of every planner's config. Every planner sees exactly the same workspace and robots.
- The benchmark's `termination` replaces every config's own. A benchmark without one is rejected, because planners compared under different budgets aren't comparable.
- `termination { deterministic: true max_iterations: N }` compares planners by iterations instead of time. Every run is then exactly reproducible, but iterations mean different amounts of work in different planners.

The shipped benchmarks are:
- `benchmarks/smoke.textproto`: about a minute, to check the setup.
- `benchmarks/single_robot.textproto`: `rrt`, `rrt_linear` and `eplanner`.
- `benchmarks/multi_robot.textproto`: `coop`, `coop_sipp`, `coord`, `priority` and `priority_rrt` on 4 queries.

## How it runs

- **One process per run.** Each run is a separate `le_demo --result=...` process. A crash or hang loses only that run. Every planner starts cold, with no cache or leftover state from the previous one. Peak memory (max RSS) is measured per run.
- **Interleaved order.** For each seed and each scene, every planner runs once. If the benchmark is interrupted, every planner still has comparable data. Slow drift of the machine (thermal throttling, background load) affects all planners alike.
- **Watchdog.** A run still alive `kill_grace_seconds` (default 30) after its time limit is killed and recorded as `killed`.
- **`--jobs=N`** runs N at a time. This is faster, but runs then compete for CPU and memory, so keep `--jobs=1` (the default) for timing comparisons.
- **Ctrl-C** stops launching new runs, lets the running ones stop cleanly, and writes the report for the finished runs.

## Output: `out/bench/<name>/`

| File | Content |
|---|---|
| `summary.md` | per scene (and all scenes pooled): planners ranked by success rate, then median time. Also printed |
| `summary.csv` | the same numbers, machine-readable |
| `runs.csv` | one row per run: status, planner seconds, process seconds, iterations, stop reason, path length, peak MB, fingerprint, config, and every planner metric (`m:<name>`) |
| `configs/` | the merged config of each (planner, scene). Replay any run: `le_demo --config=<file> --seed=<seed> --viz=connect` |
| `logs/`, `results/` | `le_demo`'s output and its result file, per run |
| `environment.txt` | date, host, CPU, threads, jobs, optimised build or not |
| `plots/` | written by `scripts/plot_bench.py` |

Because runs are reproducible ([DECISIONS](DECISIONS.md#reproducibility)), the seed and config in a row replay that exact run, for example to look at an outlier in Rerun.

## Reading the results

- **Failures are not dropped.** A run that does not solve counts at the time limit. The median and quartiles are taken over all runs, so a planner that solves 3 of 10 runs quickly does not look fast. A quantile shown as `> 120` means fewer than that share of runs solved.
- **Mean time and path length** are over solved runs only. Read them next to the success rate.
- **Times** are the planner's wall-clock seconds, including roadmap construction. `process_seconds` in `runs.csv` also includes loading the scene.
- **The plots:** "Solved within time t" is the most useful single view. It shows the share of runs solved by time t; higher and further left is better.
- **Seeds:** 10 seeds give a rough ranking. Use 20 to 50 when planners are close.
- **Scope:** results are for this machine and this build. Compare runs only when `environment.txt` matches, and always use `-c opt` (`environment.txt` records whether the build was optimised).
