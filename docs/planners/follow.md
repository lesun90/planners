# Waypoint following inside tubes: a car, or a car pulling trailers

The robot must pass a list of waypoints in order and stay inside a tube around the line from one waypoint to the next. The follow planner grows a motion tree whose vertices are grouped by the next waypoint they have to reach. Each waypoint passed multiplies a group's weight, so the tree pushes ahead; a vertex that leaves the tube is dropped. In the demo, 10 waypoints lead a car through gaps in the rings of a maze, in tubes 1.2 m wide on each side of the line.

![Waypoint following: the numbered waypoints and their tubes lead into the maze; the tree stays inside them, a branch passes every waypoint, and the car drives it](../media/follow/follow.gif)

| A car pulling 3 trailers, round the outer ring |
|---|
| [![Waypoint following with a car pulling 3 trailers](../media/follow_snake/follow_snake.png)](../media/follow_snake/follow_snake.gif) |

Click the picture for its GIF. [`scripts/media/capture.py`](../../scripts/media/capture.py) made both from the runs below.

## Run it

```bash
./le run configs/follow.conf --viz           # a car, 10 waypoints into the maze
./le run configs/follow_snake.conf --viz     # a car with 3 trailers, round the outer ring
./le run configs/follow.conf --viz "scene.follow.waypoints=[{x: 7 y: -37 radius: 3}, {x: 21.6 y: -30.8 radius: 3}, {x: 32.6 y: -18.8 radius: 3}]"
```

The waypoints are part of the scene ([`configs/follow.conf`](../../configs/follow.conf)): a centre and a tube radius each. The first is the start, the last is the goal. The viewer paints the outline of the tubes on the floor (the **Lines** layer) and numbers the waypoints.

| Demo | Robot | Waypoints | Time | Iterations |
|---|---|---|---|---|
| `follow` | car, 1.2 m wide | 10 after the start, tubes 1.2 m | 6 ms | 1,432 |
| `follow_snake` | car and 3 trailers | 7 after the start, tubes 3 m | 3 ms | 60 |

## How it works

[`algo/follow_tube.hpp`](../../le_planners/algo/follow_tube.hpp). Every vertex records the next waypoint it must reach; vertices with the same next waypoint form a group. One iteration, `FollowTube::Run`:

1. **Select a group:** the one with the largest weight. Group i starts at 10^(8 · i / (N − 1)), so each waypoint passed multiplies the weight: `Weight`, with [`algo/penalized_selector.hpp`](../../le_planners/algo/penalized_selector.hpp).
2. **Sample a target** in the disc of the group's next waypoint, the tube's radius; one time in ten, within 1 m of its centre: `Sample`.
3. **Select a vertex:** the group's vertex nearest to the target; one time in ten, a random one: `SelectVertex`.
4. **Extend.** Steer the robot's simulator toward the target for (distance / step length) + 40 to 80 steps: `Extend`. A new vertex that comes within 1 m of its next waypoint moves on to the following one. A vertex farther than the radius from the line between the previous and the next waypoint is outside the tube, and the extension stops: `AddVertex`, `IsInside`.
5. **Penalise.** The group's weight is multiplied by 0.99.

A vertex that has passed the last waypoint solves the query. The robot goes through the `Vehicle` concept: the snake model ([`robots/snake.cpp`](../../le_planners/robots/snake.cpp)) is a car-like head pulling `num_links` trailers, with `num_links: 0` a plain car.

The tubes in the viewer come from the scene loader ([`io/loaders.cpp`](../../le_planners/io/loaders.cpp), `PaintTubes`): it outlines the union of the same discs and segments that `IsInside` tests.

## Paper

D. Le and E. Plaku. *Multi-Robot Motion Planning with Dynamics via Coordinated Sampling-Based Expansion Guided by Multi-Agent Search.* IEEE Robotics and Automation Letters 4(2), pp. 1868–1875, 2019. [doi:10.1109/LRA.2019.2898087](https://doi.org/10.1109/LRA.2019.2898087). The paper follows a route with each robot of a team; this planner follows one with a single robot. Project page: <https://work.withduong.com/research/wp-follow-mp/>.

The grouping, weights and penalty follow the guided tree of [eplanner](eplanner.md), with waypoints in place of roadmap regions. The [coordinated planner](coord.md) runs the same idea per robot, against other robots' reservations (`FollowReserved`).

## Configuration

All fields: [`proto/planners/follow.proto`](../../le_planners/proto/planners/follow.proto) for the planner, `FollowScene` in [`proto/run_config.proto`](../../le_planners/proto/run_config.proto) for the waypoints, or `./le describe follow`.

| Field | Default | What it does |
|---|---|---|
| `robot` | snake | `snake {num_links: N}`; also `car`, `bullet_car`, `disc` |
| `reach_tolerance` | 1 | a waypoint is passed within this distance of its centre |
| `weight_base` | 10^8 | the last group's weight; group i gets base^(i / (N − 1)) |
| `select_penalty` | 0.99 | a selected group's weight is multiplied by this |
| `prob_select_nearest` | 0.9 | otherwise a random vertex of the group |
| `extend_min_steps`, `extend_max_steps` | 40, 80 | steps of one extension, on top of the distance to the target |

## Limits

- **The tubes are given.** The planner follows waypoints; it does not choose them. A tube through a wall, or narrower than the robot can turn in, has no solution, and the planner runs until the time limit.
- **Only the robot's centre stays in the tube.** The body and the trailers may stick out; they collide with obstacles, not with the tube's edge.
- **One robot, a static scene.**
- **Not optimal.** It stops at the first path.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/follow_tube.hpp`](../../le_planners/algo/follow_tube.hpp) | the algorithm |
| [`le_planners/algo/penalized_selector.hpp`](../../le_planners/algo/penalized_selector.hpp) | weighted groups with a selection penalty |
| [`le_planners/robots/snake.cpp`](../../le_planners/robots/snake.cpp) | the car with trailers |
| [`le_planners/io/loaders.cpp`](../../le_planners/io/loaders.cpp) | the follow scene: obstacles, waypoints, painted tubes |
| [`le_planners/planners/follow_planner.cpp`](../../le_planners/planners/follow_planner.cpp) | the planner: config, metrics |
| [`tests/algo/follow_tube_test.cpp`](../../tests/algo/follow_tube_test.cpp) | `VisitsWaypointsInOrder` |
