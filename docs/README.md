# le_planners documentation

One page per planner: a GIF of the search, the commands to run it, how it works with links into the code, the paper, its configuration and its limits.

## Planners

| Planner | What it plans | Paper | |
|---|---|---|---|
| [eplanner](planners/eplanner.md) | one robot with dynamics, a tree guided by a roadmap | [IROS14](papers/le2014.pdf) | [![eplanner](media/eplanner/eplanner.png)](planners/eplanner.md) |
| [INTERACT (tamp)](planners/tamp.md) | a car moves objects between rooms: action and motion planning | [JETAI16](papers/PaperJETAI16.pdf) | [![tamp](media/tamp/tamp.png)](planners/tamp.md) |
| [cooperative planner (coop)](planners/coop.md) | a team of robots with dynamics, one joint tree along multi-agent routes | [ICAPS17](papers/PaperICAPS17.pdf), [JAIR18](papers/PaperJAIR18.pdf) | [![coop](media/coop/coop.png)](planners/coop.md) |
| [coordinated expansion (coord)](planners/coord.md) | a team, robots take turns along multi-agent routes | [RA-L19](https://doi.org/10.1109/LRA.2019.2898087) | [![coord](media/coord/coord.png)](planners/coord.md) |
| [waypoint following (follow)](planners/follow.md) | one robot, or a car with trailers, inside tubes around waypoints | [RA-L19](https://doi.org/10.1109/LRA.2019.2898087) | [![follow](media/follow/follow.png)](planners/follow.md) |
| [HSL-RRT*](planners/hsl_rrt_star.md) | a car on a road: many obstacles, lane change, pull over, pull out | [IECON19](papers/le2019.pdf) | [![HSL-RRT*](media/hsl_pull_over/hsl_pull_over.png)](planners/hsl_rrt_star.md) |
| [Hybrid A*](planners/hybrid_astar.md) | a car parks: nose in, backed in, parallel | Dolgov et al. | [![Hybrid A*](media/park_parallel/park_parallel.png)](planners/hybrid_astar.md) |
| [RRT*](planners/rrt_star.md) | one robot, the path gets shorter until the time limit | Karaman and Frazzoli | [![RRT*](media/rrt_star/rrt_star.png)](planners/rrt_star.md) |
| [RRT](planners/rrt.md) | one robot with dynamics; the baseline | LaValle and Kuffner | [![RRT](media/rrt/rrt.png)](planners/rrt.md) |
| [prioritised (priority, priority_rrt)](planners/priority.md) | a team, one robot at a time; the baseline | baseline of ICAPS17, JAIR18 | [![priority](media/priority/priority.png)](planners/priority.md) |
| [centralized](planners/centralized.md) | a team as one robot, an RRT in the joint state; the baseline | baseline of ICAPS17, JAIR18 | [![centralized](media/centralized/centralized.png)](planners/centralized.md) |
| [gplanner](planners/gplanner.md) | a team, any robot may take any goal (experimental) | none | [![gplanner](media/gplanner/gplanner.png)](planners/gplanner.md) |
| [discrete](planners/discrete.md) | multi-agent routes on the roadmap alone, no motions | none | [![discrete](media/discrete/discrete.png)](planners/discrete.md) |

## Also

- [Architecture](architecture.md): the layers, drawn from the Bazel graph; the planner interface; same seed, same run.
- [Papers](papers/README.md): the six papers, and where each lives in the code.
- [The main README](../README.md): install, the viewer, configs, saved runs, adding a planner.
- The GIFs come from [`scripts/media/capture.py`](../scripts/media/capture.py), which drives the viewer in headless Chrome; [`stories.toml`](../scripts/media/stories.toml) holds each demo's captions.
