# Hybrid A* for car parking: forward and reverse, Reeds-Shepp

Hybrid A* plans a path for a car-like robot with a minimum turning radius: it drives arcs forward and backward, searches them with A* on a grid of (x, y, heading) cells, and finishes with an exact Reeds-Shepp curve into the goal pose. Here it parks a car in a lot: nose in, backed in, and parallel between two parked cars.

![Hybrid A* parallel parking: the search spreads through the parking lot, a Reeds-Shepp curve reaches space P3, and the car drives the path, backing into the space](../media/park_parallel/park_parallel.gif)

| Nose in, space B3 | Backed in, space B6 | Round the closed aisle, space C4 |
|---|---|---|
| [![Hybrid A* parks the car nose in, in space B3](../media/park/park.png)](../media/park/park.gif) | [![Hybrid A* backs the car into space B6](../media/park_reverse/park_reverse.png)](../media/park_reverse/park_reverse.gif) | [![Hybrid A* goes round the aisle closed by cones and parks nose in, in space C4](../media/hybrid_astar/hybrid_astar.png)](../media/hybrid_astar/hybrid_astar.gif) |

Click a picture for its GIF. [`scripts/media/capture.py`](../../scripts/media/capture.py) made all four from the runs below.

## Run it

```bash
./le run configs/park_parallel.conf --viz     # parallel, between two parked cars (P3)
./le run configs/park.conf --viz              # nose in (B3)
./le run configs/park_reverse.conf --viz      # backed in (B6)
./le run configs/hybrid_astar.conf --viz      # the cones close an aisle: it goes round to C4
./le run configs/park_reverse.conf --viz hybrid_astar.reverse=false   # forward only: it cannot back in
```

The command prints a link to the viewer. `http://localhost:9090/park_parallel/?solution=end&view=2d` opens the run with the car parked. Besides the tree, the viewer draws three layers of this planner: **expanded** (the node of each iteration), **analytic shot** (a Reeds-Shepp try, as far as it is free) and **open** (the open list, every 250 expansions).

A parking lot is a text file, [`data/parking/lot.textproto`](../../data/parking/lot.textproto): rows of spaces, which are free, and the obstacles. A config picks a space and a maneuver:

```
scene { parking { lot_file: "data/parking/lot.textproto" space: "B6" maneuver: REVERSE_IN } }
```

The car must end inside the space's lines, within 0.3 m and 5 degrees of its centre pose. Every run reports `Parked`, `BackwardLength` and `DirectionSwitches`.

## How it works

One iteration is one A* expansion, so the viewer steps through the search and a time limit stops it. The search draws no random numbers: the same query gives the same path.

1. **Cells and poses.** A node is a cell of the (x, y, heading) grid, 0.5 m and 5 degrees by default, and keeps the one continuous pose that reached it cheapest: `HybridCell` and `HybridAStar::Expand` in [`algo/hybrid_astar.hpp`](../../le_planners/algo/hybrid_astar.hpp).
2. **Motions.** From a pose, the car drives 5 arcs (full left to full right) forward and 5 backward, each 1.5 m: `KinematicCarPrimitives`. Any type that meets the `MotionPrimitives` concept fits there, for example a state lattice.
3. **Cost.** The length driven, 1.5 times for backward, plus penalties for a change of direction, for steering and for a change of steering: `CarCost` (Dolgov et al.). A motion never costs less than its length, so the heuristics stay lower bounds.
4. **Heuristic.** The larger of two lower bounds. The Reeds-Shepp length to the goal pose knows the turning radius but not the obstacles: `HybridAStar::Heuristic`. The shortest path on an occupancy grid knows the obstacles but not the turning radius: `GridHeuristic`, from `CostToGo` (a Dijkstra from the goal) in [`algo/occupancy_grid.hpp`](../../le_planners/algo/occupancy_grid.hpp).
5. **Analytic shot.** Every 10 expansions, and at every expansion within 10 m of the goal, it ranks the exact Reeds-Shepp paths from the node to the goal pose by cost and tries the 4 cheapest. It skips a path that backs up less than 0.5 m between two changes of direction. If a path is free, the search ends with it: `AnalyticDue`, `TryAnalytic`.
6. **Goal.** The pose is within the goal's tolerances, and the car's footprint lies inside the space: `AtGoal`.
7. **Search.** A* one expansion at a time, with `f = g + weight × h`: [`algo/best_first.hpp`](../../le_planners/algo/best_first.hpp). Reeds-Shepp paths: [`algo/reeds_shepp.hpp`](../../le_planners/algo/reeds_shepp.hpp). With `reverse=false`, the heuristic and the shot use Dubins paths, so they never drive in a way the primitives cannot.

The planner around the algorithm reads the config, builds the grid from the scene and reports the metrics: [`planners/hybrid_astar_planner.cpp`](../../le_planners/planners/hybrid_astar_planner.cpp). The algorithm itself needs only the standard library and glog.

## References

Hybrid A* does not come from the papers behind le_planners. This implementation follows:

- D. Dolgov, S. Thrun, M. Montemerlo and J. Diebel. *Practical Search Techniques in Path Planning for Autonomous Driving.* AAAI Workshop on Search in Artificial Intelligence and Robotics, 2008.
- D. Dolgov, S. Thrun, M. Montemerlo and J. Diebel. *Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments.* The International Journal of Robotics Research 29(5), 2010.
- J. A. Reeds and L. A. Shepp. *Optimal Paths for a Car That Goes Both Forwards and Backwards.* Pacific Journal of Mathematics 145(2), 1990.
- L. E. Dubins. *On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents.* American Journal of Mathematics 79(3), 1957.

| In the papers | In the code |
|---|---|
| Continuous states in discrete cells | `HybridCell`, `NodeData` |
| Non-holonomic heuristic without obstacles | `HybridAStar::Heuristic` (Reeds-Shepp, or Dubins forward only) |
| Holonomic heuristic with obstacles | `GridHeuristic`, `CostToGo` |
| Analytic expansion (Reeds-Shepp shot) | `AnalyticDue`, `TryAnalytic` |
| Penalties for reversing, switching direction and steering | `CarCost` |

## Configuration

Set a field in a config, or on the command line: `./le run configs/park.conf hybrid_astar.heading_bins=36`. All fields: [`proto/planners/hybrid_astar.proto`](../../le_planners/proto/planners/hybrid_astar.proto), or `./le describe hybrid_astar`.

| Field | Default | What it does |
|---|---|---|
| `turning_radius` | 4 | the tightest arc, in metres; also of the Reeds-Shepp paths |
| `steer_samples` | 5 | curvatures from full left to full right |
| `step` | 1.5 | the length of a motion |
| `reverse` | true | drive backward too (Reeds-Shepp); false: forward only (Dubins) |
| `xy_resolution`, `heading_bins` | 0.5, 72 | the grid of cells: 0.5 m, 5 degrees |
| `reverse_cost`, `switch_cost` | 1.5, 3 | backward driving costs 1.5 times; a change of direction costs 3 |
| `steer_cost`, `steer_change_cost` | 0.2, 0.5 | penalties for steering, and for changing it |
| `weight` | 1 | `f = g + weight × h`; above 1 is faster, with costlier paths |
| `reeds_shepp_heuristic`, `grid_heuristic` | true, true | the two lower bounds |
| `analytic_expansion` | true | try the Reeds-Shepp shot to the goal |
| `analytic_every`, `analytic_radius` | 10, 10 | every 10 expansions, and at every one within 10 m of the goal |
| `check_step` | 0.25 | metres between collision checks along a motion |

## Results

`./le bench benchmarks/hybrid_astar.conf --jobs 3`: 5 parking scenes and one open scene, 20 seeds each, 10 s per run, on commit `ed6452f` and an AMD Ryzen 7 6800H running 3 runs at a time. Hybrid A* draws no random numbers; the seed moves the car's start by up to 0.5 m and 5 degrees, so the 20 seeds are 20 nearby queries.

A cell gives the runs that end **parked** (inside the space's lines, within 0.3 m and 5 degrees of its centre pose) and, for Hybrid A*, the median time to its path, counting a run that did not park as 10 s.

| | nose in, B3 | backed in, B6 | parallel, P3 | dead end, B12 | round the cones, C4 |
|---|---|---|---|---|---|
| `hybrid_astar` | 20/20 · 0.17 s | 20/20 · 0.28 s | 20/20 · 1.17 s | 20/20 · 1.47 s | 20/20 · 2.33 s |
| forward only (`reverse=false`) | 20/20 · 0.12 s | 0/20 | 0/20 | 0/20 | 20/20 · 0.37 s |
| no shot (`analytic_expansion=false`) | 20/20 · 0.37 s | 20/20 · 1.11 s | 0/20 | 20/20 · 2.86 s | 18/20 · 6.28 s |
| Reeds-Shepp bound only (`grid_heuristic=false`) | 20/20 · 0.06 s | 20/20 · 0.17 s | 20/20 · 1.24 s | 20/20 · 1.43 s | 20/20 · 9.07 s |
| grid bound only (`reeds_shepp_heuristic=false`) | 20/20 · 0.17 s | 20/20 · 0.26 s | 20/20 · 0.54 s | 20/20 · 1.26 s | 20/20 · 1.31 s |
| RRT, the car's dynamics | 3/20 | 0/20 | 0/20 | 0/20 | 7/20 |
| RRT*, Reeds-Shepp connector | 6/20 | 1/20 | 0/20 | 0/20 | 5/20 |
| RRT*, Dubins connector | 4/20 | 0/20 | 0/20 | 0/20 | 3/20 |

- Hybrid A* parks in all 100 runs.
- Forward only, it cannot back in, park parallel, or get out of the dead end.
- Without the analytic shot, it never parks parallel within 10 s.
- Without the grid bound, going round the cones takes 9.07 s instead of 2.33 s: the Reeds-Shepp bound does not see obstacles. In this lot, the grid bound alone is as fast as both bounds or faster.
- RRT and RRT* stop when the car's point is in a disc at the space ([`rrt.hpp`](../../le_planners/algo/rrt.hpp), [`rrt_star.hpp`](../../le_planners/algo/rrt_star.hpp)); they do not aim for the space's heading. Where the car must back in, they arrive nose first, so they seldom end parked.
- In the open scene (`case1_q0`), all eight find a path in every run; Hybrid A* in 0.06 s (median).

`out/bench/hybrid_astar/report.html` plots success and best cost over time; `runs.csv` holds every run.

## Limits

- **Neither complete nor optimal.** A cell keeps one pose and a closed cell is never reopened. A finer grid (`xy_resolution`, `heading_bins`) finds more, at more expansions.
- **Kinematic.** The arcs know the turning radius, not speed or acceleration. The car follows the path; it does not plan how fast to drive it.
- **No smoothing.** Dolgov et al. smooth the path after the search; this implementation does not.
- **One robot, a known and static scene.**
- **Collision checks at poses 0.25 m apart** along a motion (`check_step`), not over the area swept between them.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/hybrid_astar.hpp`](../../le_planners/algo/hybrid_astar.hpp) | the algorithm: primitives, cost, heuristics, analytic shot |
| [`le_planners/algo/best_first.hpp`](../../le_planners/algo/best_first.hpp) | A*, one expansion at a time, with a payload per node |
| [`le_planners/algo/occupancy_grid.hpp`](../../le_planners/algo/occupancy_grid.hpp) | the occupancy grid and its cost to go |
| [`le_planners/algo/reeds_shepp.hpp`](../../le_planners/algo/reeds_shepp.hpp), [`connector.hpp`](../../le_planners/algo/connector.hpp) | Reeds-Shepp and Dubins paths |
| [`le_planners/planners/hybrid_astar_planner.cpp`](../../le_planners/planners/hybrid_astar_planner.cpp) | the planner: config, grid, metrics |
| [`le_planners/io/parking.cpp`](../../le_planners/io/parking.cpp), [`proto/parking.proto`](../../le_planners/proto/parking.proto) | parking lots, spaces and maneuvers |
| [`tests/algo/hybrid_astar_test.cpp`](../../tests/algo/hybrid_astar_test.cpp) | `HeuristicsAreAdmissible`, `HeuristicsCutExpansions`, `ReversingIsNeededInADeadEnd`, `EndsInsideTheRegion`, `SameRunTwice`, and more |
| [`benchmarks/hybrid_astar.conf`](../../benchmarks/hybrid_astar.conf) | the benchmark above |
