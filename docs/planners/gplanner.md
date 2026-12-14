# gplanner: unlabelled multi-robot planning (experimental)

In an unlabelled problem, any robot may take any goal: the team must cover every goal, and it does not matter which robot covers which. gplanner extends the [cooperative planner](coop.md) to that setting. It assigns goals to robots with the Hungarian algorithm from each new situation, and grows the joint tree along the multi-agent routes to the assigned goals. It is experimental: no paper describes it, and it has one demo.

![gplanner: three cars, three goals, any car may take any goal; the joint tree grows along the routes to the assigned goals](../media/gplanner/gplanner.gif)

[`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from the run below: 3 cars, seed 1, solved in 0.10 s after 170 iterations.

## Run it

```bash
./le run configs/gplanner.conf --viz
```

## How it works

[`algo/unlabeled_planner.hpp`](../../le_planners/algo/unlabeled_planner.hpp). A vertex of the joint tree remembers which goal regions no robot has reached yet on the way from the root.

1. **Assign goals.** Vertices with the same robot regions and the same uncovered goals form an action group. A new one assigns the uncovered goals to the robots with the Hungarian algorithm ([`algo/hungarian.hpp`](../../le_planners/algo/hungarian.hpp)) on roadmap distances, twice: a second round matches the goals left over (when there are more goals than robots) to the robots, from their first goals, to estimate the work after them. It runs the multi-agent search to the assigned goals and gets the weight 1000 / (routes' cost + the second round's squared distances): `FindGoals`, `AddToActionGroup`.
2. **Groups inside an action group,** keyed by the robots' regions, hold routes as in the cooperative planner: `AddToGroup`.
3. **One iteration** takes the heaviest action group (kept for 10 iterations), its heaviest group, targets along the routes, and the vertex nearest to them; then it extends all robots together for 20 to 100 steps, as in the cooperative planner: `SelectTargetAndVertex`, `Extend`. Selected groups lose weight (× 0.8).

It stops when no goal is left uncovered.

## Configuration

All fields: [`proto/planners/gplanner.proto`](../../le_planners/proto/planners/gplanner.proto), or `./le describe gplanner`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | the model of every robot |
| `abstraction` | `prm {}` | the roadmap |
| `search` | `coop_astar {}` | the multi-agent search |
| `select_penalty` | 0.8 | a selected group's weight is multiplied by this |
| `robot_min_distance` | 4 | two robots closer than this (centre to centre) collide |

## Limits

- **Covering, not occupying.** A goal counts as covered when some robot enters its roadmap region at some vertex on the branch. The robots need not be in their goals at the end, or at the same time.
- **Regions, not goal discs.** Coverage is by roadmap region, which can be larger or smaller than the goal disc.
- **Experimental.** One test (`unlabeled_planner_test.cpp`), one demo, no paper.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/unlabeled_planner.hpp`](../../le_planners/algo/unlabeled_planner.hpp) | the algorithm |
| [`le_planners/algo/hungarian.hpp`](../../le_planners/algo/hungarian.hpp) | the Hungarian algorithm |
| [`le_planners/planners/gplanner.cpp`](../../le_planners/planners/gplanner.cpp) | the planner: config, roadmap, search |
| [`tests/algo/unlabeled_planner_test.cpp`](../../tests/algo/unlabeled_planner_test.cpp), [`hungarian_test.cpp`](../../tests/algo/hungarian_test.cpp) | the planner and the assignment |
