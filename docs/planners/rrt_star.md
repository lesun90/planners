# RRT*: asymptotically optimal paths, with straight-line, Dubins or Reeds-Shepp edges

RRT* grows a tree like RRT, then keeps working after the first path. Each new vertex takes the cheapest parent among its k nearest neighbours, and those neighbours switch to the new vertex when it shortens their way from the start (rewiring). The best path gets shorter until the time limit. This one is the k-nearest variant of Karaman and Frazzoli, with the local planner as a plug-in.

![RRT* for a round robot: the tree fills the scene and rewires, the shortest path appears and straightens, and the robot drives it](../media/rrt_star/rrt_star.gif)

[`scripts/media/capture.py`](../../scripts/media/capture.py) made the GIF from a run of 200,000 iterations (`--deterministic --max-iterations 200000`).

## Run it

```bash
./le run configs/rrt_star.conf --viz                                    # round robot, straight lines, 10 s
./le run configs/rrt_star.conf --viz rrt_star.connector.dubins={}       # forward only, turning radius 3
./le run configs/rrt_star.conf --viz rrt_star.connector.reeds_shepp={}  # forward and backward
./le run configs/rrt_star.conf --viz rrt_star.rewire_factor=0           # no rewiring: the ablation
```

The viewer draws the tree as it is after each iteration: a rewired edge leaves it, and the **removed edges** layer shows it dashed. An iteration also shows its **sample**, the **extension** (or the **blocked** one), the **neighbourhood** that may give the parent or be rewired, and the **best path** so far. Green ticks on the slider mark the iterations where the best path got shorter.

## How it works

RRT* must join two given configurations exactly, to choose a parent and to rewire. A robot simulator steered by PID, as in [RRT](rrt.md), cannot. So RRT* takes a `Connector` ([`algo/connector.hpp`](../../le_planners/algo/connector.hpp)): a type with `Connect(a, b)`, and a path with `Length()` and `At(s)`. There are three connectors: straight lines for a round robot that moves in any direction (the `disc` vehicle), Dubins paths for a car that drives forward, and Reeds-Shepp paths for one that also backs up. The robot's dynamics are those of the connector.

One iteration, `RrtStar::Iterate` in [`algo/rrt_star.hpp`](../../le_planners/algo/rrt_star.hpp):

1. **Sample** a configuration; with probability `goal_bias`, the goal.
2. **Extend.** Connect the nearest vertex to the sample and cut the path at `max_step`. Stop if the path collides (checks every `check_step` along it): `PathFree`.
3. **Choose the parent** among the k nearest vertices: the lowest cost from the start plus edge cost, with a free edge. The candidates are sorted by that cost, so the first free one wins. k = `rewire_factor` · e (1 + 1/d) · log n with d = 3: `NumNear`.
4. **Rewire.** Each near vertex that is cheaper to reach through the new vertex gets it as its parent. `Reparent` ([`algo/tree.hpp`](../../le_planners/algo/tree.hpp)) updates the cost of its whole subtree.
5. **Best path.** If a goal vertex got cheaper, record the cost: `UpdateBest`, and `CostTrace` in [`algo/anytime.hpp`](../../le_planners/algo/anytime.hpp).

It runs until the time or iteration limit, or with `stop_at_first_solution`, until the first path. `rewire_factor: 0` turns steps 3 and 4 off: then it is an RRT with exact steering, for comparison.

## References

- S. Karaman and E. Frazzoli. *Sampling-based Algorithms for Optimal Motion Planning.* The International Journal of Robotics Research 30(7), 2011.
- L. E. Dubins, 1957, and J. A. Reeds and L. A. Shepp, 1990: the curves of the connectors; see [Hybrid A*](hybrid_astar.md#references).

| In the paper | In the code |
|---|---|
| `Steer`, exact local planning | `Connector`: `StraightLineConnector`, `DubinsConnector`, `ReedsSheppConnector` |
| k-nearest RRT*, k(n) = k_RRG log n | `NumNear` |
| `ChooseParent` | `Iterate`, step 3 |
| `Rewire` | `Iterate`, step 4; `Reparent` |

## Configuration

`./le run configs/rrt_star.conf rrt_star.max_step=3`. All fields: [`proto/planners/rrt_star.proto`](../../le_planners/proto/planners/rrt_star.proto), or `./le describe rrt_star`.

| Field | Default | What it does |
|---|---|---|
| `robot` | car | its shape, sampling and collision check; the demo uses `disc` |
| `connector` | `straight_line` | or `dubins {turning_radius}`, `reeds_shepp {turning_radius}` (3 m) |
| `max_step` | 5 | the longest new edge |
| `goal_bias` | 0.05 | the share of samples at the goal |
| `rewire_factor` | 1 | k = rewire_factor · e (1 + 1/3) · log n; 1 is the smallest with the guarantee, 0 turns rewiring off |
| `check_step` | 0.25 | metres between collision checks along an edge |
| `stop_at_first_solution` | false | stop at the first path |
| `nearest_neighbors` | `NN_GNAT` | `NN_LINEAR` scans every vertex; same tree |

## Limits

- **Paths, not trajectories.** The result is a sequence of configurations joined by the connector, with no speed profile. Only a robot that can follow the connector's curves exactly can drive it.
- **No kinodynamic connector.** Joining two states of the car's full dynamics needs a two-point boundary solver; SST, which only simulates forward, would fit the same tree code. Neither exists here yet.
- **Goal is a disc.** It does not aim for a heading at the goal; see [Hybrid A*](hybrid_astar.md) for parking.
- **Slow convergence after the first seconds**: the cost improves at a rate near n^(-1/d).
- **Collision checks every 0.25 m** along an edge, not over the area swept between them.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/rrt_star.hpp`](../../le_planners/algo/rrt_star.hpp) | the algorithm |
| [`le_planners/algo/connector.hpp`](../../le_planners/algo/connector.hpp) | the `Connector` concept: straight lines, Dubins, Reeds-Shepp |
| [`le_planners/algo/reeds_shepp.hpp`](../../le_planners/algo/reeds_shepp.hpp) | Reeds-Shepp paths |
| [`le_planners/algo/tree.hpp`](../../le_planners/algo/tree.hpp), [`anytime.hpp`](../../le_planners/algo/anytime.hpp) | `TreeChildren`, `Reparent`, the observer hooks; `CostTrace` |
| [`le_planners/robots/disc.cpp`](../../le_planners/robots/disc.cpp) | the round robot |
| [`le_planners/planners/rrt_star_planner.cpp`](../../le_planners/planners/rrt_star_planner.cpp) | the planner: config, connector choice, metrics |
| [`tests/algo/rrt_star_test.cpp`](../../tests/algo/rrt_star_test.cpp) | `TreeStaysValidThroughRewiring`, `BestCostNeverIncreases`, `ConvergesToTheStraightLineInAnEmptyWorld`, `WithoutRewiringItIsAPlainRrtAndCostsMore`, `SameSeedSameTreeWithEitherNearestNeighborBackend`, `WorksWithTheDubinsConnector`, and more |
| [`tests/algo/connector_test.cpp`](../../tests/algo/connector_test.cpp) | `RandomPairsEndAtTheGoalAndAreNoShorterThanTheLine`, and `PrefixOfAPathIsTheShortestPathToItsEnd`, the property test that found rounding turning a zero-length Dubins segment into a full circle |
