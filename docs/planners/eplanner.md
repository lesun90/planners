# eplanner: a roadmap guides a tree for a robot with dynamics (IROS 2014)

A roadmap of the free space knows the way to the goal, and a motion tree knows the robot's dynamics. eplanner combines them: the roadmap's regions are weighted by their roadmap distance to the goal, and the tree grows from the heaviest region toward the next regions on the roadmap's path. A region loses weight each time it is picked, so a tree stuck behind a wall turns to other regions. It is the single-robot planner of [IROS14], and the guide that the multi-robot planners build on.

![eplanner: a roadmap covers the scene, the motion tree follows it toward the goal, and the car pulls its 3 trailers along the path](../media/eplanner/eplanner.gif)

The demo is scene 2 of [IROS14]: a car that pulls trailers through narrow passages. [`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from the run below: 30 iterations, 0.23 s.

## Run it

```bash
./le run configs/eplanner.conf --viz                                    # a car with 3 trailers, case1, query 0
./le run configs/eplanner.conf --viz eplanner.robot.car={}              # one car, no trailers
./le run configs/eplanner.conf --viz eplanner.abstraction.tri={}        # a triangulation as the roadmap
./le run configs/eplanner.conf --viz eplanner.heuristic_exponent=2      # a weaker pull toward the goal
```

The viewer shows the **roadmap** (blue) and the motion tree on top of it.

## How it works

**The roadmap** ([`abstraction/prm_abstraction.cpp`](../../le_planners/abstraction/prm_abstraction.cpp)). A coarse triangulation of the free space seeds a PRM: one collision-free sample per triangle, plus the start and the goal, each joined to its 10 nearest samples by straight edges 5 to 8 m long. If start and goal end up disconnected, it relaxes the edge length and adds samples. A region is the set of points nearest to one roadmap node. Dijkstra from the goal gives every region its distance and path to the goal: [`algo/roadmap.hpp`](../../le_planners/algo/roadmap.hpp). Any graph with point location and in-region sampling can stand in: `abstraction.tri` uses the triangles themselves ([`tri_abstraction.cpp`](../../le_planners/abstraction/tri_abstraction.cpp)).

**The guided tree** ([`algo/region_guided_tree.hpp`](../../le_planners/algo/region_guided_tree.hpp)). The tree's vertices are grouped by the region they lie in (the paper's tree groups). One iteration, `RegionGuidedTree::Iterate`:

1. **Select a region.** The region with the largest weight among those with vertices: `SelectRegion`. A region's first weight is 10^5 · ((d_max − d) / (d_max − d_min))^8, where d is its roadmap distance to the goal: `RegionWeight`. A region at the smallest distance starts at 10^5, one at the largest near 0.
2. **Select a target.** With probability 0.05, the goal. Otherwise, with probability 0.85, a point near one of the next 10 regions on the region's roadmap path to the goal. Otherwise, a random point: `SelectTarget`.
3. **Select a vertex.** The region's vertex nearest to the target; one time in ten, a random vertex of the region: `SelectVertex`.
4. **Extend.** Drive the robot's simulator from that vertex toward the target, 20 to 100 steps, as in [RRT](rrt.md): `ExtendFrom` in [`algo/tree.hpp`](../../le_planners/algo/tree.hpp). Each step is a vertex, added to its region's group: `AddVertex`.
5. **Penalise.** The region's weight is multiplied by 0.85. When it falls below a small threshold, all weights are scaled back up together.

A vertex in the goal disc ends the search. The tree uses the robot only through the `Vehicle` concept ([`algo/vehicle.hpp`](../../le_planners/algo/vehicle.hpp)), so the same code drives the car, the snake with trailers, or the Bullet car.

## Paper

D. Le and E. Plaku. *Guiding Sampling-Based Tree Search for Motion Planning with Dynamics via Probabilistic Roadmap Abstractions.* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2014. [PDF](../papers/le2014.pdf). Algorithm 1 of [JAIR18](../papers/PaperJAIR18.pdf) describes the PRM seeded per triangle used here.

| In the paper | In the code |
|---|---|
| III.A Roadmap abstraction | `PrmAbstraction` ([`prm_abstraction.cpp`](../../le_planners/abstraction/prm_abstraction.cpp)), `Roadmap` |
| III.A.2 Expanding from a tree group: vertices grouped by region | `RegionData`, `AddVertex`, `ExtendFrom` |
| III.B Heuristic costs based on the roadmap: Dijkstra from the goal | `Roadmap::ComputeGoalData`, `DistToGoal`, `PathToGoal` |
| III.C Guiding the expansion: select a tree group, a target, a vertex | `SelectRegion`, `RegionWeight`, `SelectTarget`, `SelectVertex` |
| Algorithm 1, the main loop with the selection penalty | `Iterate` |

## Configuration

`./le run configs/eplanner.conf eplanner.select_penalty=0.7`. All fields: [`proto/planners/eplanner.proto`](../../le_planners/proto/planners/eplanner.proto) and [`proto/abstraction.proto`](../../le_planners/proto/abstraction.proto), or `./le describe eplanner`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car (the demo: `snake`, 3 trailers) | `car`, `snake`, `bullet_car` or `disc` |
| `abstraction` | `prm {}` | the roadmap: `prm` (seeded per triangle) or `tri` (the triangles) |
| `abstraction.prm.num_neighbors`, `min_edge`, `max_edge` | 10, 5, 8 | how the PRM joins its samples |
| `goal_bias` | 0.05 | the share of targets at the goal |
| `select_penalty` | 0.85 | a selected region's weight is multiplied by this |
| `heuristic_exponent` | 8 | how hard the weights favour regions near the goal |
| `prob_select_nearest` | 0.9 | otherwise extend a random vertex of the region |
| `extend` | 20 / 100 / 1 / 5 | min and max steps, steering probability, reach tolerance |

## Limits

- **The roadmap is geometric.** Its edges are straight lines that ignore the robot's turning radius, so a roadmap path can be one the robot cannot follow; the penalty then moves the search elsewhere, at a cost in time.
- **A roadmap is built per query.** Its cost is paid every run.
- **Not optimal.** It stops at the first path.
- **One robot.** The [cooperative planner](coop.md) carries the same guide to a team.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/region_guided_tree.hpp`](../../le_planners/algo/region_guided_tree.hpp) | the algorithm |
| [`le_planners/algo/roadmap.hpp`](../../le_planners/algo/roadmap.hpp) | the region graph, distances and paths to the goal |
| [`le_planners/abstraction/prm_abstraction.cpp`](../../le_planners/abstraction/prm_abstraction.cpp), [`tri_abstraction.cpp`](../../le_planners/abstraction/tri_abstraction.cpp) | the two roadmaps |
| [`le_planners/algo/tree.hpp`](../../le_planners/algo/tree.hpp) | the tree, `ExtendFrom` |
| [`le_planners/planners/eplanner.cpp`](../../le_planners/planners/eplanner.cpp) | the planner: config, roadmap, metrics |
| [`tests/algo/region_guided_tree_test.cpp`](../../tests/algo/region_guided_tree_test.cpp), [`roadmap_test.cpp`](../../tests/algo/roadmap_test.cpp) | the guided tree and the roadmap |
