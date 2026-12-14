# discrete: multi-agent paths on the roadmap alone

The discrete planner runs only the first half of the [cooperative planner](coop.md): the multi-agent search on the roadmap, with no motion tree and no dynamics. Each robot gets a route from roadmap region to roadmap region, and the routes do not conflict. It shows the routes the searches hand to the motion planners, and their run time without any motion planning.

![discrete: twenty robots, routes found on the roadmap by Cooperative A*, robots moved from region centre to region centre](../media/discrete/discrete.gif)

[`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from the run below: 20 robots on sceneA, seed 1. The search took 0.4 ms; building the roadmap took the rest of the 1.36 s.

## Run it

```bash
./le run configs/discrete.conf --viz                         # 20 robots, Cooperative A*
./le run configs/discrete.conf --viz discrete.search.sipp={}
./le run configs/discrete.conf --viz discrete.search.pas={}
```

## How it works

[`planners/discrete_planner.cpp`](../../le_planners/planners/discrete_planner.cpp):

1. Build the roadmap ([`abstraction/prm_abstraction.cpp`](../../le_planners/abstraction/prm_abstraction.cpp)).
2. Locate each robot's start and goal in a region.
3. Run the multi-agent search once: Cooperative A* ([`algo/coop_astar.hpp`](../../le_planners/algo/coop_astar.hpp)), SIPP ([`algo/sipp.hpp`](../../le_planners/algo/sipp.hpp)) or Push and Swap ([`planning/pas_search.cpp`](../../le_planners/planning/pas_search.cpp)).
4. Report the routes as paths through the region centres, one step per region.

The viewer draws the routes on the **Discrete path** layer. There is no search tree to show.

## Configuration

All fields: [`proto/planners/discrete.proto`](../../le_planners/proto/planners/discrete.proto), or `./le describe discrete`.

| Field | Default | What it does |
|---|---|---|
| `abstraction` | `prm {}` | the roadmap |
| `search` | `coop_astar {}` | `coop_astar`, `sipp {}` or `pas {}` |

## Limits

- **No motions.** The paths join region centres with straight lines; no robot model drives them, and robots move as points.
- **Conflicts only on the roadmap.** The search keeps robots out of the same region at the same step; nothing checks their bodies against each other between centres.

## Source

| File | What it holds |
|---|---|
| [`le_planners/planners/discrete_planner.cpp`](../../le_planners/planners/discrete_planner.cpp) | the planner |
| [`le_planners/algo/multi_agent.hpp`](../../le_planners/algo/multi_agent.hpp) | multi-agent routes: checks and costs |
| [`le_planners/algo/coop_astar.hpp`](../../le_planners/algo/coop_astar.hpp), [`sipp.hpp`](../../le_planners/algo/sipp.hpp), [`planning/pas_search.cpp`](../../le_planners/planning/pas_search.cpp) | the three searches |
| [`tests/algo/coop_astar_test.cpp`](../../tests/algo/coop_astar_test.cpp), [`sipp_test.cpp`](../../tests/algo/sipp_test.cpp) | `SolvesCrossing`, `SingleAgentIsItsShortestPath`, `SingleAgentNeverCrashes` |
