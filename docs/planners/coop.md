# Cooperative multi-robot motion planning with dynamics (ICAPS 2017, JAIR 2018)

Several cars, each with its own dynamics, must reach their goals without hitting the obstacles or each other. The cooperative planner grows one motion tree in the joint state of all the robots. A multi-agent search on a roadmap gives each robot a route that does not conflict with the others' routes, and the tree follows those routes. The tree's vertices are grouped by the roadmap regions the robots are in. A group that stops making progress loses weight, and the search runs again from there for new routes.

![The cooperative planner: three cars cross the scene; the tree grows along the multi-agent routes until every car reaches its goal](../media/coop/coop.gif)

| ICAPS'17 scene, 3 cars | SIPP routes, 4 robots | Push and Swap, 3 cars | 10 Bullet physics cars |
|---|---|---|---|
| [![The cooperative planner on the ICAPS'17 scene](../media/coop_icaps17/coop_icaps17.png)](../media/coop_icaps17/coop_icaps17.gif) | [![The cooperative planner guided by SIPP routes, sceneA](../media/coop_sipp/coop_sipp.png)](../media/coop_sipp/coop_sipp.gif) | [![The cooperative planner guided by Push and Swap, case2](../media/coop_pas/coop_pas.png)](../media/coop_pas/coop_pas.gif) | [![The cooperative planner with 10 Bullet raycast vehicles on sceneA](../media/coop_bullet/coop_bullet.png)](../media/coop_bullet/coop_bullet.gif) |

Click a picture for its GIF. [`scripts/media/capture.py`](../../scripts/media/capture.py) made all five from the runs below.

## Run it

```bash
./le run configs/coop.conf --viz           # 3 cars, case1, Cooperative A* routes
./le run configs/coop_icaps17.conf --viz   # the ICAPS'17 scene and settings
./le run configs/coop_sipp.conf --viz      # SIPP routes, sceneA, 4 robots
./le run configs/coop_pas.conf --viz       # Push and Swap routes, case2, 3 cars
./le run configs/coop_bullet.conf --viz    # 10 Bullet raycast vehicles, sceneA (build with --//:with_bullet)
./le run configs/coop.conf --viz coop.search.sipp={}   # swap the search on any scene
```

| Demo | Robots | Time | Iterations |
|---|---|---|---|
| `coop` | 3 | 0.43 s | 4,967 |
| `coop_icaps17` | 3 | 0.11 s | 277 |
| `coop_sipp` | 4 | 1.16 s | 150 |
| `coop_pas` | 3 | 2.42 s | 28,527 |
| `coop_bullet` | 10 | 1.66 s | 254 |

Seed 1 of each config, the runs the GIFs show. `coop_bullet` is scene 1 of [JAIR18] (its Fig. 1): 10 robots, simulated by the Bullet physics engine. The viewer draws the **roadmap**, and the tree as one branch per robot, in the robot's colour.

## How it works

**The roadmap.** The PRM of [eplanner](eplanner.md#how-it-works), seeded per triangle ([`abstraction/prm_abstraction.cpp`](../../le_planners/abstraction/prm_abstraction.cpp)), built so every robot's start and goal are connected. Roadmap edges are free for one robot alone, so the multi-agent search only has to avoid robot-robot conflicts.

**The multi-agent search** is a plug-in: any function from (start regions, goal regions) to one route per robot: `MultiAgentSearchFn` in [`algo/team.hpp`](../../le_planners/algo/team.hpp). There are three:

- Windowed Cooperative A* (WHCA*): robots in random order through a space-time reservation table: [`algo/coop_astar.hpp`](../../le_planners/algo/coop_astar.hpp).
- Safe Interval Path Planning (SIPP), prioritised: [`algo/sipp.hpp`](../../le_planners/algo/sipp.hpp).
- Push and Swap: [`planning/pas_search.cpp`](../../le_planners/planning/pas_search.cpp).

**The motion tree** ([`algo/cooperative_planner.hpp`](../../le_planners/algo/cooperative_planner.hpp)). A vertex holds the state of every robot. Its key is the tuple of regions the robots occupy; vertices with the same key form a group, the paper's equivalence class. The first vertex of a new key runs the multi-agent search from those regions; a group gets the routes and the weight 1000 / (the routes' cost). If the search fails, the vertex joins no group. One iteration, `CooperativePlanner::Run`:

1. **Select a group:** the one with the largest weight: `SelectGroup`.
2. **Select targets and a vertex.** Each robot takes a target in the next region of its route; one time in ten, a random point: `RobotAgent::GenerateTarget` in [`algo/robot_agent.hpp`](../../le_planners/algo/robot_agent.hpp). The vertex is the group's vertex nearest to the targets (summed squared distances); one time in ten, a random one: `SelectTargetAndVertex`.
3. **Extend.** For 20 to 100 steps, steer every robot toward its target, in a random order, and simulate one step. A robot that reaches its target takes the next one on its route. Stop when a robot hits an obstacle or two robots come within 4 m. Each step is a vertex: `Extend`, `TeamValid` in [`algo/team.hpp`](../../le_planners/algo/team.hpp).
4. **Penalise.** The group's weight is multiplied by 0.8. When it falls below a small threshold, the weights are scaled back up and the group runs the search again, for new routes.

The team is solved when every robot is in its goal disc at the same vertex. Robots go through the `Vehicle` concept, so cars, snakes and Bullet cars mix.

## Papers

- D. Le and E. Plaku. *Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics.* International Conference on Automated Planning and Scheduling (ICAPS), 2017. [PDF](../papers/PaperICAPS17.pdf).
- D. Le and E. Plaku. *Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion Planning.* Journal of Artificial Intelligence Research 63, pp. 361–390, 2018. [PDF](../papers/PaperJAIR18.pdf).
- D. Silver. *Cooperative Pathfinding.* AIIDE, 2005 (WHCA*). M. Phillips and M. Likhachev. *SIPP: Safe Interval Path Planning for Dynamic Environments.* ICRA, 2011. R. Luna and K. E. Bekris. *Push and Swap: Fast Cooperative Path-Finding with Completeness Guarantees.* IJCAI, 2011.

| In [JAIR18] | In the code |
|---|---|
| 4.1.1 Discrete abstraction via roadmaps; Algorithm 1 | `PrmAbstraction`, `Roadmap` |
| 4.1.2 Multi-agent search over the discrete abstraction | `MultiAgentSearchFn`; `coop_astar`, `sipp`, `pas` |
| 4.2 Motion tree in the composite continuous state space | `TeamTree`, `TeamVertex` ([`algo/team.hpp`](../../le_planners/algo/team.hpp)) |
| 4.3 Partitioning the motion tree into equivalence classes | `AddToGroup`, `Group`, keyed by the region tuple |
| 4.4.1 Selecting an equivalence class: route costs and penalties | `SelectGroup`, the weight, the penalty, `Search` again |
| 4.4.2 Expanding an equivalence class along roadmap routes | `SelectTargetAndVertex`, `GenerateTarget`, `Extend` |
| Algorithm 2 | `CooperativePlanner::Run` |

## Configuration

`./le run configs/coop.conf coop.select_penalty=0.5`. All fields: [`proto/planners/coop.proto`](../../le_planners/proto/planners/coop.proto) and [`proto/search.proto`](../../le_planners/proto/search.proto), or `./le describe coop`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | the model of every robot: `car`, `snake`, `bullet_car`, `disc` |
| `abstraction` | `prm {}` | the roadmap |
| `search` | `coop_astar {depth: 5}` | `coop_astar`, `sipp {}` or `pas {}` |
| `search.coop_astar.fallback_to_shortest_path` | true | a robot whose space-time search fails takes its own shortest route, which may conflict; false (the ICAPS'17 setting): the pass fails |
| `min_steps`, `max_steps` | 20, 100 | steps of one extension |
| `prob_select_nearest` | 0.9 | otherwise a random vertex of the group |
| `select_penalty` | 0.8 | a selected group's weight is multiplied by this |
| `robot_min_distance` | 4 | two robots closer than this (centre to centre) collide |

## Limits

- **Robots collide as discs.** Two robots collide when their centres are closer than 4 m, not when their footprints overlap.
- **The joint state grows with the team.** Each vertex stores every robot's state, and a group is a tuple of regions, so memory and the number of groups grow with each robot added.
- **Paths wander.** The cars loop and back up on the way: the extension steers toward sampled targets, and nothing smooths the result.
- **Not optimal.** It stops at the first solution.
- **The search's own limits carry over.** WHCA* and prioritised SIPP can fail on a query that has routes; a failed search leaves the group without routes until it is searched again.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/cooperative_planner.hpp`](../../le_planners/algo/cooperative_planner.hpp) | the algorithm |
| [`le_planners/algo/robot_agent.hpp`](../../le_planners/algo/robot_agent.hpp) | per-robot targets along a route |
| [`le_planners/algo/team.hpp`](../../le_planners/algo/team.hpp) | the joint tree, team validity |
| [`le_planners/algo/multi_agent.hpp`](../../le_planners/algo/multi_agent.hpp) | multi-agent routes: checks and costs |
| [`le_planners/algo/coop_astar.hpp`](../../le_planners/algo/coop_astar.hpp), [`sipp.hpp`](../../le_planners/algo/sipp.hpp), [`planning/pas_search.cpp`](../../le_planners/planning/pas_search.cpp) | the three searches |
| [`le_planners/planners/coop_planner.cpp`](../../le_planners/planners/coop_planner.cpp) | the planner: config, roadmap, search, metrics |
| [`tests/algo/cooperative_planner_test.cpp`](../../tests/algo/cooperative_planner_test.cpp), [`coop_astar_test.cpp`](../../tests/algo/coop_astar_test.cpp), [`sipp_test.cpp`](../../tests/algo/sipp_test.cpp), [`robot_agent_test.cpp`](../../tests/algo/robot_agent_test.cpp) | the planner and its parts |
