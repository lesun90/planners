# RRT* in le_planners: what it took, and what changed

This report has two parts. The first is RRT*: how it is built and how it does against RRT. The second is the friction: what made a new algorithm slow to add, show and compare, and what is fixed now.

The goal is that the next student can go from an idea to an algorithm that is shown in the viewer and benchmarked in one afternoon.

## 1. RRT*

### The steering decision

RRT* must join two given configurations exactly, to choose a parent and to rewire. The robots of the framework cannot. They are simulators with a PID controller: they steer towards a point and drive forward (`Vehicle` concept, [`algo/vehicle.hpp`](../le_planners/algo/vehicle.hpp)).

There were three options:

- (a) An exact local planner (straight lines, Dubins paths) and geometric RRT*. The dynamics are those of the local planner.
- (b) Kinodynamic rewiring: drive from the new parent to the child and accept it if it arrives near enough. A rewired child then has a different state, and its subtree is no longer a valid trajectory.
- (c) A sparse kinodynamic planner (SST), which needs only forward simulation.

The choice is (a). It is the textbook algorithm, it has the optimality guarantee, and its tests can be exact. Its robot is the one the local planner describes: with straight lines, a round robot that moves in any direction, the `disc` vehicle ([`robots/disc.hpp`](../le_planners/robots/disc.hpp)). The demo and the benchmark use it, so the viewer does not show a car sliding sideways. The local planner is an extension point, the `Connector` concept ([`algo/connector.hpp`](../le_planners/algo/connector.hpp)): three members (`Connect`, `Length`, `At`). There are two connectors, straight lines and Dubins paths. A shooting connector for the car's dynamics, or (c), fits the same place. The `Vehicle` concept does not change.

### The algorithm

[`algo/rrt_star.hpp`](../le_planners/algo/rrt_star.hpp): Karaman and Frazzoli (2011), k-nearest variant.

1. Sample a configuration; with probability `goal_bias`, the goal.
2. Connect the nearest vertex to it; cut the path at `max_step`. Stop if the path collides.
3. Choose the parent among the k nearest: the lowest cost-to-come plus edge cost, with a free edge. k = `rewire_factor` · e(1 + 1/d) · log n, with d = 3.
4. Rewire: each near vertex that is cheaper through the new vertex gets it as its parent. `Reparent` changes the cost of its whole subtree.
5. If the best goal vertex is cheaper, record the cost in the trace.

It runs until the time or iteration limit (`stop_at_first_solution` stops at the first). `rewire_factor: 0` turns steps 3 and 4 off: then it is a plain RRT with exact steering, the ablation.

```bash
./le run configs/rrt_star.conf --viz
./le run configs/rrt_star.conf --viz connector.dubins={}
./le run configs/rrt_star.conf --viz rewire_factor=0
./le bench benchmarks/rrt_star.conf
```

### Tests

[`tests/algo/rrt_star_test.cpp`](../tests/algo/rrt_star_test.cpp) and [`tests/algo/connector_test.cpp`](../tests/algo/connector_test.cpp):

- The tree stays valid through rewiring: cost = parent cost + edge cost, every edge is free, depth = parent depth + 1, no cycle.
- The best cost never goes up.
- In a world with no obstacle, the cost comes within 3% of the straight line.
- Over 5 seeds, RRT* costs less than the same planner without rewiring.
- The same seed gives the same tree, with GNAT or with a linear scan.
- Dubins paths end at the goal, are no shorter than the straight line, and a prefix of a path is the shortest path to its end.

The last property test found a bug. Rounding made some Dubins segments of length 0 into full circles, so reconnecting to a point cut from a path (what RRT* does in every iteration) gave a loop of length 2πr. The connector now finds single arcs directly and has tolerances.

### Results

`benchmarks/rrt_star.conf`: 4 planners, 3 queries (case1 q0 and q1, case2 q0), 20 seeds, 5 s per run, one run at a time (AMD Ryzen 7 6800H, optimised build). All 240 runs solved. To make them again: `./le bench benchmarks/rrt_star.conf`, then open `out/bench/rrt_star/report.html`.

![Benchmark, all scenes](images/rrt_star_bench.png)

Median best cost over the 60 runs of each planner (all scenes):

| planner | first solution (median) | cost at 0.5 s | cost at 5 s |
|---|---|---|---|
| rrt (kinodynamic, car) | 51 ms | 58.79 | 58.79 |
| rrt_star_norewire | 1.7 ms | 58.11 | 58.09 |
| rrt_star | 4.6 ms | 50.02 | 49.93 |
| rrt_star_dubins | 15 ms | 52.09 | 51.82 |

The RRT* variants plan for the round robot (`disc`, radius 1), rrt for the car. Per query, at 5 s, rrt_star is 10.1%, 9.8% and 15.1% cheaper than rrt_star_norewire (case1 q0, case1 q1, case2 q0).

How to read it:

- **The fair comparison is rrt_star against rrt_star_norewire.** They use the same sampling, the same connector and the same collision check; only choose-parent and rewiring differ. Rewiring makes the path 14% shorter. The first solution takes almost three times as long (4.6 ms against 1.7 ms), because choose-parent checks more edges.
- **rrt is not a fair baseline for the cost.** It plans a trajectory for the car's dynamics (PID steering, speed, steering angle), while rrt_star plans a path for the round robot. Its first solution is slower (51 ms) and longer, but it is a trajectory the car can drive. RRT* with Dubins paths is the closest to it: a robot that drives forward with a turning radius, without speed limits.
- **Most of the gain comes early.** rrt_star is within 0.3% of its 5 s cost after 0.5 s. With straight lines and these open scenes, k-nearest RRT* gets close to the optimum fast, then improves slowly, as the theory says (the rate is about n^(-1/d)).
- **The Dubins version costs 3 to 5% more** than the straight lines. It must keep the turning radius, so this is expected.
- **The sanity checks pass**: the first solution takes milliseconds for every RRT* variant, and the cost goes down with time.

## 2. Friction log

What slowed down adding RRT*, in the order it came up. "Cost" is a rough estimate of the time it took, or would have taken without a fix.

| # | Needed | Found | Cost | Fix |
|---|---|---|---|---|
| 1 | Join two configurations exactly | The `Vehicle` concept can only steer towards a point and simulate (`algo/vehicle.hpp:18`) | half a day, to decide | `Connector` concept, two connectors |
| 2 | Change a vertex's parent | `TreeVertex` has no children, and nothing updates the costs below a moved vertex (`algo/tree.hpp:24`). `g_cost` existed, but only one planner set it | 1 h | `TreeChildren`, `Reparent` |
| 3 | Keep improving after the first solution | The tree planners stop at their first solution (`algo/rrt.hpp:49`), and nothing in the framework holds a cost over time | 1 h | `CostTrace`, anytime loop in `rrt_star.hpp` and in the template |
| 4 | See the tree after a rewire | The viewer only adds edges: a tree is rows that accumulate up to the time cursor (`viz/rerun_listener.cpp`, `FlushEdges`; `scripts/le_blueprint.py:34`). The listener had no way to remove an edge (`planning/planner.hpp`, `OnTreeEdge` only). After rewiring, the view showed edges that were not in the tree | half a day | tree snapshots, best path, Best cost view |
| 5 | Compare RRT* with RRT | `le_bench` took the whole run time as the time to solve (`bench/report.cpp:58`), so an anytime planner looked as slow as a failure. A result held only the final path length (`proto/result.proto:16`) | 2 h | `first_solution_seconds`, `cost_trace`, `traces.csv`, cost-over-time table |
| 6 | Plot a benchmark | `scripts/plot_bench.py` needs matplotlib, which is in neither the container nor a plain host. The plots could not be made | 30 min | HTML report, standard library only, made by `./le bench` |
| 7 | Add the planner | 7 places to edit by hand (README, "Add a planner"): proto, oneof, class, registration, two BUILD lists, config | 30 min each time | `./le new planner NAME` |
| 8 | Read solve times | Times were printed with 2 decimals, so millisecond solutions showed as `0.00` | 5 min | 3 significant digits |
| 9 | Trust the Dubins connector | Rounding turned 0-length segments into full circles (found by a property test, see Part 1) | 1 h | single arcs found directly, tolerances |
| 10 | Script `./le again` | It opens the viewer and waits for Ctrl-C by default | 5 min | none needed: `--viz none` (it is meant for looking) |

## 3. Audit

Ranked by how much it helps the next new algorithm, divided by the effort. Evidence is at the commit before this work (`e777cfe`).

| Rank | Area | Issue | Evidence | Who it hurts | Fix | Effort | Status |
|---|---|---|---|---|---|---|---|
| 1 | Benchmark | Plots need matplotlib, which is not installed | `scripts/plot_bench.py:94` | everyone who benchmarks | stdlib HTML report from `./le bench` | S | done |
| 2 | Framework | 7 manual edits to add a planner | README "Add a planner" | every new algorithm | `./le new planner` + `scripts/templates/planner/` | S | done |
| 3 | Benchmark | Anytime planners timed by their whole run; no cost over time | `bench/report.cpp:58`, `proto/result.proto:16` | every anytime or optimizing planner | `first_solution_seconds`, `cost_trace`, `traces.csv`, table and plot | M | done |
| 4 | Viz | Edges can only be added | `planning/planner.hpp:68`, `viz/rerun_listener.cpp` `FlushEdges`, `le_blueprint.py:34` | every planner that rewires, prunes or repairs a tree (RRT*, SST, RRT^X, BIT*) | `OnTreeEdgeRemoved`, snapshots | M | done |
| 5 | Viz | No best path or cost over time | `planning/planner.hpp` | every anytime planner | `OnBestPath`, Best cost view, Result panel | S | done |
| 6 | Framework | No tree surgery: no children, no subtree cost update | `algo/tree.hpp:24` | every planner that rewires | `TreeChildren`, `Reparent`, observer hooks | S | done |
| 7 | Framework | No exact local planner | `algo/vehicle.hpp:18` | every optimal planner (RRT*, PRM*, FMT*, BIT*) | `Connector` concept, straight line, Dubins | M | done |
| 8 | Framework | Tree planners stop at their first solution | `algo/rrt.hpp:49` | anytime planners | anytime loop shown in `rrt_star.hpp` and the template | S | done (pattern, not a shared base class) |
| 9 | Viz | Tree edges are drawn as straight segments, also when the edge is a Dubins curve | `OnTreeEdge(from, to)` | curved-edge planners | pass the edge's points, or a polyline hook | S | left |
| 10 | Framework | No radius query in the nearest-neighbour index | `algo/nearest_neighbors.hpp` (Nearest, KNearest only) | r-disc RRT*, FMT* | `WithinRadius` in GNAT and the linear scan | S | left (k-nearest suffices) |
| 11 | Framework | Path cost is fixed to the (x, y) length | `algo/tree.hpp:71` (`Trajectory::Length`) | planners with other costs (time, energy, clearance) | a cost function next to the connector | M | left: `cost_trace` carries the planner's own cost, `path_length` stays (x, y) |
| 12 | Benchmark | Ranking is by success and time only | `bench/report.cpp`, `Summarize` | optimizing planners | rank by cost at a time, as an option | S | left |
| 13 | Benchmark | An A/B test of one field needs a bench file | `benchmarks/*.conf` with `set:` | quick experiments | `./le bench CONFIG --vary field=a,b` | M | left |
| 14 | Framework | Kinodynamic RRT* (b) or SST (c) | Part 1 | dynamic models | a shooting connector, or SST | L | left |
| 15 | Viz | One `LOG(INFO)` line per iteration fills the terminal, and RRT* does 100,000 iterations a second | `algo/rrt.hpp`, `apps/le_demo/main.cpp` | everyone who runs a planner | quiet terminal by default, `--verbose`; per-iteration words go to the viewer | S | done |
| 16 | Viz | The viewer's axis is seconds, so the iterations of a fast planner pile up in one frame | `viz/rerun_listener.cpp` (one "time" timeline) | everyone who studies how a tree grows | a trace in iterations (`viz/trace_writer.hpp`) and a viewer with a play bar (`scripts/le_viewer.html`) | M | done |
| 17 | Viz | An algorithm cannot draw what it decides (a sample, the rewiring radius) or say why | no API | every new algorithm | `algo/debug_draw.hpp`: drawings, notes, values, and context such as the current task action | S | done |
| 18 | Viz | Rerun cannot show only one iteration, or hide a removed edge: per-entity time ranges in a blueprint are ignored, and `Clear` does not hide older rows in a range view (Rerun 0.22) | experiments | readers of the viewer | own viewer; Rerun stays as `--viz rerun` | M | done |

Not a problem: reproducibility. The same seed gives the same tree for RRT* too, `./le again` repeats a time-limited RRT* run exactly (same fingerprint, same 26 improvements), and the fingerprints of all 19 existing demo configs did not change.

## 4. Add an algorithm

1. `./le new planner foo`. This writes:
   - `le_planners/algo/foo.hpp`: the algorithm, a goal-biased tree search to start from,
   - `le_planners/planners/foo_planner.cpp`: reads the config, runs the algorithm, reports,
   - `le_planners/proto/planners/foo.proto`: its config fields,
   - `configs/foo.conf`: a demo,
   - `tests/algo/foo_test.cpp`: tests on a toy robot.

   It also adds the planner to `run_config.proto` and the BUILD files.
2. `./le test //tests/algo:foo_test`. The tests pass at once.
3. Change `Iterate()` in `foo.hpp`. To change parents, use `TreeChildren` and `Reparent` (`algo/tree.hpp`). To join two configurations exactly, take a `Connector` (`algo/connector.hpp`). To be anytime, loop until the limit and call `trace_.Improve(...)` with each better cost.
4. Add a field: write it in `foo.proto`, read it with `opt_.field()`, set it with `./le run configs/foo.conf foo.field=3`.
5. `./le run configs/foo.conf --viz`. The viewer shows the tree, rewiring and the best path, from the observer hooks that `TreeEdges` connects, iteration by iteration. To show what an iteration decides, draw and write with `algo/debug_draw.hpp` (the template draws its sample and nearest vertex).
6. Compare: add `planners { label: "foo" config: "configs/foo.conf" }` to a `benchmarks/*.conf`, run `./le bench`, and open `out/bench/<name>/report.html`.

## 5. What is left

The audit items marked "left" (9 to 14). The most useful next ones are the curved tree edges in the viewer (9) and ranking by cost (12), both small.
