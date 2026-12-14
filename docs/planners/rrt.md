# Kinodynamic RRT: a car with PID steering

RRT grows a tree of states from the start. Each iteration samples a point, takes the nearest vertex, and drives the robot's simulator toward the point for a random number of steps; every step is a new vertex. It stops when a vertex reaches the goal disc. The tree's edges are trajectories the car can drive, with its speed and steering limits. In le_planners it is the baseline the guided planners are measured against.

![Kinodynamic RRT: the tree spreads through the scene from the car, a branch reaches the goal, and the car drives it](../media/rrt/rrt.gif)

[`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from the run below.

## Run it

```bash
./le run configs/rrt.conf --viz                                 # one car, case1, query 0
./le run configs/rrt.conf --viz rrt.nearest_neighbors=NN_LINEAR # same tree, linear scan
./le run configs/rrt.conf --viz rrt.goal_bias=0.2
```

The command prints a link to the viewer. Step through the iterations: each one draws its **sample** (or **goal sample**), the **nearest vertex**, and a note of how the extension stopped: all its steps, a collision, or the target reached.

## How it works

1. **Sample.** A configuration (x, y, heading) uniform in the scene; with probability `goal_bias`, the goal's centre: `Rrt::Iterate` in [`algo/rrt.hpp`](../../le_planners/algo/rrt.hpp).
2. **Nearest.** The vertex nearest to the sample, Euclidean over (x, y, heading), from a GNAT index: [`algo/nearest_neighbors.hpp`](../../le_planners/algo/nearest_neighbors.hpp), [`algo/gnat.hpp`](../../le_planners/algo/gnat.hpp).
3. **Extend.** Set the simulator to that vertex's state and steer toward the sample for 20 to 100 steps. Each step that is free becomes a vertex. Stop at a collision, or within `reach_tolerance` of the sample: `ExtendFrom` in [`algo/tree.hpp`](../../le_planners/algo/tree.hpp).
4. **Goal.** A vertex inside the goal disc ends the search: `Rrt::AddVertex`.

The robot is a simulator, not a local planner. `ExtendFrom` needs only what the `Vehicle` concept gives ([`algo/vehicle.hpp`](../../le_planners/algo/vehicle.hpp)): set a state, steer toward a point, simulate one step, check the state. The car ([`robots/car.cpp`](../../le_planners/robots/car.cpp)) has the state (x, y, heading, speed, steering angle) and the controls acceleration and steering rate, integrated with Runge-Kutta 4. Two PID controllers turn a target point into controls: one for the steering angle, one for the speed. It backs up when the target is behind it and close. The same tree code runs the snake, the Bullet car, or any type that meets the concept.

## References

- S. M. LaValle and J. J. Kuffner. *Randomized Kinodynamic Planning.* The International Journal of Robotics Research 20(5), 2001.
- [IROS14] and [JAIR18] use this RRT as their unguided baseline; see [the papers](../papers/README.md).

## Configuration

`./le run configs/rrt.conf rrt.goal_bias=0.1`. All fields: [`proto/planners/rrt.proto`](../../le_planners/proto/planners/rrt.proto), or `./le describe rrt`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | the vehicle model: `car`, `snake`, `bullet_car` or `disc` ([`proto/robots.proto`](../../le_planners/proto/robots.proto)) |
| `goal_bias` | 0.05 | the share of samples at the goal |
| `extend.min_steps`, `extend.max_steps` | 20, 100 | simulation steps of one extension, drawn uniformly |
| `extend.prob_steer` | 1 | otherwise apply one random control for the whole extension |
| `extend.reach_tolerance` | 5 | stop the extension this close to the sample |
| `nearest_neighbors` | `NN_GNAT` | `NN_LINEAR` scans every vertex; same answers |

## Limits

- **Not optimal.** It stops at the first path and does not improve it. The path wanders: it follows random samples.
- **Slow through narrow passages.** Few samples fall into them, and the nearest vertex can lie on the wrong side of a wall. [eplanner](eplanner.md) uses a roadmap to get through.
- **Goal is a disc.** It does not aim for a heading at the goal, so it cannot park; see [Hybrid A*](hybrid_astar.md).
- **One robot.** For a team, see [priority_rrt](priority.md) and [centralized](centralized.md).

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/rrt.hpp`](../../le_planners/algo/rrt.hpp) | the algorithm |
| [`le_planners/algo/tree.hpp`](../../le_planners/algo/tree.hpp) | the tree, `ExtendFrom`, trajectory extraction |
| [`le_planners/algo/vehicle.hpp`](../../le_planners/algo/vehicle.hpp) | the `Vehicle` concept |
| [`le_planners/robots/car.cpp`](../../le_planners/robots/car.cpp) | the car: dynamics, PID steering |
| [`le_planners/algo/gnat.hpp`](../../le_planners/algo/gnat.hpp), [`nearest_neighbors.hpp`](../../le_planners/algo/nearest_neighbors.hpp) | nearest-neighbour index |
| [`le_planners/planners/rrt_planner.cpp`](../../le_planners/planners/rrt_planner.cpp) | the planner: config, metrics |
| [`tests/algo/rrt_test.cpp`](../../tests/algo/rrt_test.cpp) | `ReachesGoalAroundObstacle`, `InvalidStartIsReported`, `SameSeedSameTreeWithEitherNearestNeighborBackend`, `TimeLimitedRunCanBeReplayed` |
