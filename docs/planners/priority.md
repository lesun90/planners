# Prioritised multi-robot planning: one robot at a time, with a guided tree or an RRT

The simplest way to plan for a team: pick a robot, plan its motion alone, and reserve where it is at every time step. Then plan the next robot against the reservations, and so on. Each robot is a single-robot problem with moving obstacles. le_planners has two versions, the baselines of [ICAPS17] and [JAIR18]: `priority` plans each robot with the roadmap-guided tree of [eplanner](eplanner.md), `priority_rrt` with an [RRT](rrt.md).

![Prioritised planning with the guided tree: four robots are planned one after the other, each tree avoiding the robots planned before it, then they drive together](../media/priority/priority.gif)

| `priority_rrt`: one RRT per robot |
|---|
| [![Prioritised planning with an RRT per robot](../media/priority_rrt/priority_rrt.png)](../media/priority_rrt/priority_rrt.gif) |

Click the picture for its GIF. [`scripts/media/capture.py`](../../scripts/media/capture.py) made both from the runs below.

## Run it

```bash
./le run configs/priority.conf --viz       # guided tree per robot, sceneA, 4 robots
./le run configs/priority_rrt.conf --viz   # RRT per robot, same query
./le run configs/priority.conf --viz scene.multi_robot.scene_file=data/multi_robot/case1/case1.txt scene.multi_robot.query_file=data/multi_robot/case1/case1query0.txt   # a corridor: the first robot can block the others
```

| Demo | Robots | Time | Iterations |
|---|---|---|---|
| `priority` | 4 | 1.33 s | 288 |
| `priority_rrt` | 4 | 0.22 s | 22,060 |

Seed 1 of each config. The viewer draws each robot's tree in the robot's colour, one robot after the other.

## How it works

Both planners keep a reservation table: for every robot already planned, its position at every time step, and its last position held from then on ([`algo/reservation.hpp`](../../le_planners/algo/reservation.hpp)).

1. **Pick the next robot** at random among those without a path: `NextRobot`.
2. **Plan it alone,** with a tree whose vertices must keep `reserve_clearance` (4 or 5 m) from every reserved robot at the same time step: `ClearOfReserved`. A vertex's time step is its depth in the tree.
3. **Accept a path** that reaches the goal only if its end stays `goal_clearance` (5 m) from where the other robots are after it arrives: `EndClearOfReserved`. Otherwise the tree keeps growing.
4. **Reserve** the path and go back to 1. The team is solved when every robot has a path; shorter paths are padded so all end together.

The two differ in the tree:

- `priority` ([`algo/priority_planner.hpp`](../../le_planners/algo/priority_planner.hpp)) runs a `RegionGuidedTree` ([`algo/region_guided_tree.hpp`](../../le_planners/algo/region_guided_tree.hpp)) one iteration at a time, with the reservation checks as its `extra_valid` and `accept_solution` hooks. The guided tree knows nothing of the other robots; the two hooks bring them in.
- `priority_rrt` ([`algo/priority_rrt_planner.hpp`](../../le_planners/algo/priority_rrt_planner.hpp)) grows an RRT: random targets, the goal one time in ten, the nearest vertex, 20 to 100 steps of the robot's simulator: `Iterate`.

A robot's path is final once reserved: no planner goes back to change an earlier robot.

## Papers

Prioritised planning is the decoupled baseline of [ICAPS17] and [JAIR18] (section 5.2, *Comparisons to Prioritized and Centralized Approaches*); see [the papers](../papers/README.md). The idea goes back to M. Erdmann and T. Lozano-Pérez, *On Multiple Moving Objects*, Algorithmica 2, 1987.

## Configuration

All fields: [`proto/planners/priority.proto`](../../le_planners/proto/planners/priority.proto), [`priority_rrt.proto`](../../le_planners/proto/planners/priority_rrt.proto), or `./le describe priority`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | the model of every robot |
| `abstraction` | `prm {}` (`priority`), `tri {}` (`priority_rrt`) | the roadmap; `priority_rrt` uses it only to sample near the goal |
| `reserve_clearance` | 4 (`priority`), 5 (`priority_rrt`) | distance to a reserved robot at the same time step |
| `goal_clearance` | 5 | distance from the goal to the other robots after arrival |
| `nearest_neighbors` | `NN_GNAT` | `priority_rrt` only |

## Limits

- **Incomplete.** An earlier robot's path is never revised, so an order that blocks a later robot fails until the time limit. The planners draw one random order per robot and do not retry with another.
- **Clearance as a disc.** Robots keep a distance between centres, not between footprints.
- **Time steps, not times.** A tree vertex's time is its depth; robots with different step lengths would not line up.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/priority_planner.hpp`](../../le_planners/algo/priority_planner.hpp) | prioritised planning with the guided tree |
| [`le_planners/algo/priority_rrt_planner.hpp`](../../le_planners/algo/priority_rrt_planner.hpp) | prioritised planning with an RRT |
| [`le_planners/algo/reservation.hpp`](../../le_planners/algo/reservation.hpp) | the reservation checks |
| [`le_planners/planners/priority_planner.cpp`](../../le_planners/planners/priority_planner.cpp), [`priority_rrt_planner.cpp`](../../le_planners/planners/priority_rrt_planner.cpp) | the planners: config, roadmap, viewer hooks |
| [`tests/algo/priority_planner_test.cpp`](../../tests/algo/priority_planner_test.cpp), [`priority_rrt_planner_test.cpp`](../../tests/algo/priority_rrt_planner_test.cpp) | both planners |
