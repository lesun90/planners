# Coordinated expansion: robots take turns along multi-agent routes

The coordinated planner takes the routes of the [cooperative planner](coop.md) but not its joint tree. In each round, the robots move one after the other, in a random order. Each one plans a stretch of motion along its route with a tree of its own, and the robots that moved earlier in the round are its moving obstacles. A round's progress is split by the regions the robots reach, and the next round starts from the most promising split, as the cooperative planner's groups do.

![Coordinated expansion: three cars take turns along their routes, round after round, until all three reach their goals](../media/coord/coord.gif)

[`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from the run below. The thin lines are each robot's trees, round after round; the green lines are the motion each round keeps.

## Run it

```bash
./le run configs/coord.conf --viz                      # 3 cars, case1, Cooperative A* routes
./le run configs/coord.conf --viz coord.search.sipp={}
```

The demo, seed 1: 3 cars, solved in 0.25 s after 16 rounds.

## How it works

[`algo/coordinated_planner.hpp`](../../le_planners/algo/coordinated_planner.hpp). A group is keyed, as in the cooperative planner, by the tuple of roadmap regions the robots are in, and holds the multi-agent routes from there ([`algo/team.hpp`](../../le_planners/algo/team.hpp), `MultiAgentSearchFn`). Instead of tree vertices, a group holds histories: one trajectory per robot that ends in those regions.

One round, `CoordinatedPlanner::Extend`:

1. **Select** the group with the largest weight, 1000 / (cost of its routes), and one of its histories at random: `SelectGroup`.
2. **Shuffle** the robots' order.
3. **Plan each robot in turn** along its route: `RobotAgent::FollowRegionPath` in [`algo/robot_agent.hpp`](../../le_planners/algo/robot_agent.hpp). The route's region centres become waypoints with 8 m tubes, and a tree follows them as the [follow planner](follow.md) does: `FollowReserved` in [`algo/follow_reserved.hpp`](../../le_planners/algo/follow_reserved.hpp). Its vertices keep 2.5 m from every robot reserved at the same time step: those planned earlier in the round along their new motion, the others at their last position. It runs 500 to 550 iterations and returns its path to the goal, or the vertex that got furthest along the waypoints. If no robot path is valid after 5 tries, the group is dropped.
4. **Split the round.** Step through the round's motions in time; each time the robots' region tuple changes, the history so far joins that tuple's group, which runs the multi-agent search when it is new: `AddGroupData`.
5. **Penalise** the group: its weight is multiplied by 0.1. Below a small threshold, the weights are scaled back up and the group searches again for new routes.

The team is solved when every robot's last position is within 5 m of its goal.

## Paper

D. Le and E. Plaku. *Multi-Robot Motion Planning with Dynamics via Coordinated Sampling-Based Expansion Guided by Multi-Agent Search.* IEEE Robotics and Automation Letters 4(2), pp. 1868–1875, 2019. [doi:10.1109/LRA.2019.2898087](https://doi.org/10.1109/LRA.2019.2898087). Project page: <https://work.withduong.com/research/multi-mp/>.

It builds on the routes, groups and penalties of [JAIR18](../papers/PaperJAIR18.pdf) (sections 4.1 to 4.4), and on prioritised planning with a reservation table: see [priority](priority.md).

## Configuration

All fields: [`proto/planners/coord.proto`](../../le_planners/proto/planners/coord.proto), or `./le describe coord`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | the model of every robot |
| `abstraction` | `prm {}` | the roadmap |
| `search` | `coop_astar {}` | `coop_astar`, `sipp {}` or `pas {}` |
| `select_penalty` | 0.1 | a selected group's weight is multiplied by this |
| `goal_tolerance` | 5 | a robot this close to its goal is done |

## Limits

- **A robot moves only in its turn.** In a round, robots planned later see the earlier ones' new motions; robots planned earlier see the later ones only at their last positions, so their motion can run into a later robot's start. Nothing checks the final team trajectory again. In the demo, two cars come within 2.6 m of each other, centre to centre, where the cooperative planner keeps 4 m; their footprints never overlap.
- **Goal within 5 m.** A robot is done when its last position is within `goal_tolerance` of the goal, which is looser than the goal discs of the other planners.
- **Robots as discs.** Clearance is between centres, not footprints.
- **Not optimal.** It stops at the first solution.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/coordinated_planner.hpp`](../../le_planners/algo/coordinated_planner.hpp) | the algorithm |
| [`le_planners/algo/follow_reserved.hpp`](../../le_planners/algo/follow_reserved.hpp) | one robot's tree along waypoints, against reservations |
| [`le_planners/algo/robot_agent.hpp`](../../le_planners/algo/robot_agent.hpp) | routes into waypoints: `FollowRegionPath` |
| [`le_planners/planners/coord_planner.cpp`](../../le_planners/planners/coord_planner.cpp) | the planner: config, roadmap, search, viewer hook |
| [`tests/algo/coordinated_planner_test.cpp`](../../tests/algo/coordinated_planner_test.cpp), [`follow_reserved_test.cpp`](../../tests/algo/follow_reserved_test.cpp) | the planner and its tree |
