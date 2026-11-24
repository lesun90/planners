# Algorithm catalogue (`le_planners/algo`)

Paper tags such as [ICAPS17] refer to [papers/README.md](papers/README.md).

`le_planners/algo` is header-only and depends only on the C++20 standard library. Copy the folder into any project, or depend on `//le_planners/algo` with Bazel. Each row is one header with one usage-example test.

| Header | Algorithm | Reference | Example test |
|---|---|---|---|
| `graph_search.hpp` | A* / Dijkstra over implicit graphs (`AStar`, `LambdaGraph`) | Hart, Nilsson & Raphael, 1968 | `graph_search_test.cpp` |
| `hungarian.hpp` | optimal assignment (`SolveAssignment`) | Kuhn, 1955; Munkres, 1957 | `hungarian_test.cpp` |
| `disjoint_set.hpp` | union-find | Tarjan, 1975 | `disjoint_set_test.cpp` |
| `gnat.hpp` | GNAT: exact nearest / k-nearest in any metric space | Brin, 1995 | `gnat_test.cpp` |
| `nearest_neighbors.hpp` | index used by the planners: GNAT or linear scan, identical answers |  | `nearest_neighbors_test.cpp` |
| `pid.hpp` | PID controller |  | `pid_test.cpp` |
| `integration.hpp` | RK4 step, constant-acceleration time step |  | `integration_test.cpp` |
| `penalized_selector.hpp` | penalised weighted group selection | research planners | `penalized_selector_test.cpp` |
| `random.hpp` | seeded sampling helpers, identical on every standard library |  | `random_test.cpp` |
| `roadmap.hpp` | region graph + per-goal shortest paths | [IROS14], [ICAPS17], [JAIR18] | `roadmap_test.cpp` |
| `coop_astar.hpp` | windowed Cooperative A* | Silver, 2005; used in [ICAPS17], [JAIR18] | `coop_astar_test.cpp` |
| `sipp.hpp` | Safe Interval Path Planning (prioritised) | Phillips & Likhachev, 2011; used in [JAIR18] | `sipp_test.cpp` |
| `rrt.hpp` | kinodynamic RRT | LaValle & Kuffner, 2001 | `rrt_test.cpp` |
| `region_guided_tree.hpp` | abstraction-guided expansion ("E planner") | [IROS14] | `region_guided_tree_test.cpp` |
| `follow_tube.hpp` | tube-constrained waypoint following | [waypoint following](https://withduong.com/research/wp-follow-mp/) | `follow_tube_test.cpp` |
| `follow_reserved.hpp` | waypoint following against reserved trajectories |  | `follow_reserved_test.cpp` |
| `robot_agent.hpp` | per-robot targets along region paths | [ICAPS17], [JAIR18] | `robot_agent_test.cpp` |
| `cooperative_planner.hpp` | **cooperative multi-robot planner (ICAPS'17)** | [ICAPS17], [JAIR18] | `cooperative_planner_test.cpp` |
| `coordinated_planner.hpp` | decoupled coordination | [coordinated expansion](https://withduong.com/research/multi-mp/) | `coordinated_planner_test.cpp` |
| `priority_planner.hpp` | prioritised planning (guided tree) | baseline in [ICAPS17], [JAIR18] | `priority_planner_test.cpp` |
| `priority_rrt_planner.hpp` | prioritised planning (RRT) | baseline in [JAIR18] | `priority_rrt_planner_test.cpp` |
| `centralized_planner.hpp` | composite-space RRT | baseline in [ICAPS17], [JAIR18] | `centralized_planner_test.cpp` |
| `unlabeled_planner.hpp` | unlabelled multi-robot (Hungarian goal assignment) | experimental | `unlabeled_planner_test.cpp` |

Shared types: `types.hpp` (points, `Disc`, `Termination`, `Metrics`), `tree.hpp` (`Tree`, `Trajectory`, `ExtendFrom`), `team.hpp` (`TeamSolution`, composite tree, `TeamValid`), `multi_agent.hpp` (`MultiAgentQuery`, `MultiAgentPaths`, `PathsCost`), `reservation.hpp`, `geometry2d.hpp`, `vehicle.hpp` (the `Vehicle` concept).

The task-and-motion planner, INTERACT [JETAI16], lives in `le_planners/tamp`. Its discrete layer (rooms, doors, objects, PDDL) is specific to that domain ([DECISIONS](DECISIONS.md#structure)).

## Minimal use

```cpp
#include "le_planners/algo/rrt.hpp"

MyRobot robot;  // satisfies le_planners::algo::Vehicle
le_planners::algo::Rrt<MyRobot> rrt(robot, le_planners::algo::Disc{18, 18, 1.0});
le_planners::algo::Rng rng(42);
if (rrt.Run({.max_seconds = 5}, rng) == le_planners::algo::PlanStatus::kSolved)
    use(rrt.Solution().cfgs);
```

`examples/algo_standalone.cpp` and every `tests/algo/*_test.cpp` contain complete, runnable versions with toy robots and graphs.
