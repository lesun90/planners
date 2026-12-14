# Centralized multi-robot planning: one RRT in the joint state of the team

The centralized planner treats the team as one robot. A vertex of its tree holds every robot's state; one extension drives all the robots at once, each toward its own random target. It needs no roadmap and no coordination rule, and it pays for that in samples: the joint space grows with every robot. It is the centralized baseline of [ICAPS17] and [JAIR18].

![The centralized planner: two cars, one tree in their joint state; the tree fills the scene until both cars are at their goals at once](../media/centralized/centralized.gif)

[`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from the run below: 2 cars, seed 1, solved in 28.8 s after 52,969 iterations.

## Run it

```bash
./le run configs/centralized.conf --viz                    # 2 cars, case1, query 0
./le run configs/centralized.conf --viz scene.multi_robot.num_robots=3   # 3 cars
```

## How it works

[`algo/centralized_planner.hpp`](../../le_planners/algo/centralized_planner.hpp). One iteration, `CentralizedPlanner::Run`:

1. **Targets.** Each robot draws a random point; about one time in five, a point at its goal: `RobotAgent::GenerateRandomTarget` in [`algo/robot_agent.hpp`](../../le_planners/algo/robot_agent.hpp).
2. **Vertex.** The vertex whose robots are nearest to their targets, by the sum of the distances, scanning every vertex from the newest: `SelectVertex`.
3. **Extend.** For 20 to 100 steps, steer every robot toward its target and simulate one step. Stop when a robot hits an obstacle, two robots come within 5 m, or every robot reaches its target. Each step is a vertex: `Extend`, `TeamValid` in [`algo/team.hpp`](../../le_planners/algo/team.hpp).

The team is solved when every robot is in its goal disc at the same vertex.

## Papers

The centralized baseline of [ICAPS17] and [JAIR18] (section 5.2, *Comparisons to Prioritized and Centralized Approaches*); see [the papers](../papers/README.md). It is the kinodynamic RRT of S. M. LaValle and J. J. Kuffner (IJRR, 2001) in the composite state space.

## Configuration

All fields: [`proto/planners/centralized.proto`](../../le_planners/proto/planners/centralized.proto), or `./le describe centralized`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | the model of every robot |
| `abstraction` | `tri {}` | used only to sample near each goal |
| `min_steps`, `max_steps` | 20, 100 | steps of one extension |
| `robot_min_distance` | 5 | two robots closer than this (centre to centre) collide |

## Limits

- **Scales badly with the team.** The joint state space grows with every robot, and the random targets of the robots do not work together.
- **A linear scan for the nearest vertex.** `SelectVertex` looks at every vertex in every iteration, so an iteration gets slower as the tree grows.
- **Robots as discs.** Two robots collide when their centres are closer than 5 m.
- **Not optimal.** It stops at the first solution.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/centralized_planner.hpp`](../../le_planners/algo/centralized_planner.hpp) | the algorithm |
| [`le_planners/algo/team.hpp`](../../le_planners/algo/team.hpp) | the joint tree, team validity |
| [`le_planners/planners/centralized_planner.cpp`](../../le_planners/planners/centralized_planner.cpp) | the planner: config, metrics, viewer hook |
| [`tests/algo/centralized_planner_test.cpp`](../../tests/algo/centralized_planner_test.cpp) | `SolvesTwoRobots` |
