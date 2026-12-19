# HSL-RRT*: on-road path planning that starts from the last solution

HSL-RRT* plans the path of a car on a road while the car drives. It is RRT* with two changes. The tree grows in **SL** coordinates, s along the road and l across it, so every road is straight to the planner. And each planning cycle starts from **H**istorical data: the nodes of the last cycle's solution join the new tree first, so a good path is not searched for twice. This is the path planner of the IECON 2019 paper. Its speed planner is not here.

![HSL-RRT* pulls over: the car passes a stopped car, then stops on the shoulder in a gap between parked cars](../media/hsl_pull_over/hsl_pull_over.gif)

| Many obstacles (Figure 4) | Short lane change (Figure 5) | Merge after a pull-over (Figure 7) |
|---|---|---|
| [![HSL-RRT* weaves between obstacles on a curved road](../media/hsl_rrt_star/hsl_rrt_star.png)](../media/hsl_rrt_star/hsl_rrt_star.gif) | [![HSL-RRT* changes lanes behind two stopped cars](../media/hsl_lane_change/hsl_lane_change.png)](../media/hsl_lane_change/hsl_lane_change.gif) | [![HSL-RRT* pulls out of a gap on the shoulder and passes a stopped car](../media/hsl_pull_out/hsl_pull_out.png)](../media/hsl_pull_out/hsl_pull_out.gif) |

Click a picture for its GIF. [`scripts/media/capture.py`](../../scripts/media/capture.py) made all four from the runs below. The scenes follow the figures of the paper, with one difference: in Figures 6 and 7 three other cars drive, and here every other car stands still.

## Run it

```bash
./le run configs/hsl_rrt_star.conf --viz       # a curved road with many obstacles
./le run configs/hsl_lane_change.conf --viz    # two stopped cars block the lane close ahead
./le run configs/hsl_pull_over.conf --viz      # stop on the shoulder, in a gap between parked cars
./le run configs/hsl_pull_out.conf --viz       # out of the gap, past a stopped car, back into the lane
./le run configs/hsl_rrt_star.conf --viz hsl_rrt_star.use_history=false   # every cycle from nothing: the ablation
```

With seed 1, the four demos take 25, 12, 10 and 12 planning cycles.

The viewer's first iteration of each cycle shows the nodes it took from the last solution: **history kept** and **history rejected**. The **car** outline is where the cycle plans from, and the **goal line** is how far a solution must get. The green line is the path driven so far and the cycle's best solution.

A road is a text file in [`data/road/`](../../data/road/): its curvature, its lanes, and what stands on it. A config picks the road, the start, the lane to drive in, and where to end, at a distance or at a stop:

```
scene {
  road {
    road_file: "data/road/pull_over.textproto"
    start { lane: "middle" s: 4 }
    target_lane: "middle"
    stop { lane: "shoulder" s: 58.5 gap_start: 47 gap_end: 63 }
  }
}
```

## How it works

[`algo/hsl_rrt_star.hpp`](../../le_planners/algo/hsl_rrt_star.hpp). `HslRrtStar::Run` repeats a planning cycle and a short drive until the car is at its goal. One cycle:

1. **Root.** The tree starts at the car, in SL: s, l and the derivatives of l by s. The car continues its last path, so they come from that path: `BeginCycle`.
2. **History.** The nodes of the last solution that the car has not passed join the tree, in order, through the same step as a sample. Each one is checked again, so a node that an obstacle now blocks is dropped. If nothing changed, the tree starts as the rest of the last path, exactly: the rest of a quintic is again a quintic between the same ends.
3. **Samples.** s is uniform up to 50 m ahead, and l is normal about the lane's centre: `Sample`.
4. **Extend**, for history and samples alike: `Extend`. The neighbours are the nodes within 25 m in SL. The cheapest one behind the new node with a valid curve becomes its parent. If there is none, the node is dropped. Then the nodes ahead that are cheaper to reach through the new one move under it. `Reparent` ([`algo/tree.hpp`](../../le_planners/algo/tree.hpp)) updates the cost of all their descendants.
5. **Solution.** The cheapest node past the goal line, 40 m ahead. Near the end of the road, it is the goal itself: `UpdateBest`.

Then the car drives the first 5 m of the solution, sees the obstacles up to 35 m ahead, and plans again: `FinishCycle`, `Drive`. A cycle without a solution is a stall: the car waits and the next cycle tries again.

**Curves.** An edge is a quintic polynomial l(s) that meets l, l′ and l″ at both ends ([`algo/quintic.hpp`](../../le_planners/algo/quintic.hpp)). The road's curvature has no jumps either ([`algo/frenet.hpp`](../../le_planners/algo/frenet.hpp)), so the path driven has none, also where two cycles meet. Every edge goes forward along the road, so rewiring cannot make a cycle in the tree. An edge is valid if, at every check, the car's footprint is on the road and 0.2 m clear of every obstacle seen, and the curvature fits a turning radius of 5 m.

**Cost** (equation 2). The sum of four integrals along the curve: its length; l″², how sharply it moves across the road; (1 − clearance / 1.5 m)² where an obstacle is closer than 1.5 m; and the squared distance from the lane's centre. The weights are 1, 100, 5 and 0.1.

## Results

[`benchmarks/hsl_rrt_star.conf`](../../benchmarks/hsl_rrt_star.conf): the four roads, 20 seeds, with and without history, the same number of samples in every cycle. All 480 runs reach the goal. Medians over the seeds, with history / without, for cycles of 200 samples:

| Road | Cost of the path driven | Change between two solutions | Mean time of a cycle |
|---|---|---|---|
| Many obstacles | **182.7** / 191.2 | **0.21** / 0.35 m | 19.5 / 17.2 ms |
| Lane change | **73.4** / 73.7 | **0.09** / 0.12 m | 13.1 / 12.7 ms |
| Pull over | **90.8** / 94.1 | **0.19** / 0.30 m | 9.9 / 8.9 ms |
| Pull out | **95.2** / 97.7 | **0.17** / 0.40 m | 9.1 / 7.6 ms |

The change is the mean distance across the road between one cycle's solution and the next, where they overlap. History makes it 30 to 60% smaller: the plan stays steadier. The path costs 0.4 to 4.4% less.

History matters more when there is less time to plan. With 50 samples in a cycle (1 to 2 ms), the path on the first road costs 189 with history and 214 without, and the car waits for a solution in 5 cycles against 89, over the 20 runs. On the other three roads together it waits in 55 cycles against 178.

The times are from one core of an AMD Ryzen 7 6800H. The paper gives a cycle 0.03 s. On the first road, the slowest cycle of a run takes 37 ms (median); on the others, less than 20 ms. `cycle_seconds: 0.03` sets the paper's limit, and then a run depends on the speed of the machine.

## Paper

D. Le, Z. Liu, J. Jin, K. Zhang and B. Zhang. *Historical Improvement Optimal Motion Planning with Model Predictive Trajectory Optimization for On-road Autonomous Vehicle.* IECON 2019, 45th Annual Conference of the IEEE Industrial Electronics Society, pp. 5223–5230, 2019. [PDF](../papers/le2019.pdf), [doi:10.1109/IECON.2019.8927189](https://doi.org/10.1109/IECON.2019.8927189). Project page: <https://work.withduong.com/research/hsl-mp/>.

| In the paper | In the code |
|---|---|
| SL projection (Algorithm 1, line 1) | `ReferenceLine::ToSl`, `ToCartesian` |
| Adding the previous solution H (lines 3 and 4) | `BeginCycle` |
| `SamplePathNode` (line 7) | `Sample` |
| `ExtendPathTree`, `ConnectToParent`, `Rewire` (Algorithm 2) | `Extend` |
| `GenerateCurve` | `Quintic` |
| `PathValid`, `PathCost` (equation 2) | `OpenCost`, `ObstacleCost` |
| `GetPath`, `AddPathHistory` (lines 9 and 10) | `UpdateBest`, `FinishCycle` |

Where the code differs from the paper, or fills in what the paper leaves open:

- **Obstacles stay in XY.** The paper projects them to SL. Here the car's footprint is checked in XY, which is exact on a curve.
- **Nothing moves but the car.** The paper also checks the predicted paths of moving obstacles.
- **Descendants' costs.** The paper's `Rewire` changes the cost of the rewired node only. Here its whole subtree is updated.
- **Cost terms and weights.** The paper names the four terms without formulas or values. These are this code's.
- **Goal samples.** 5% of the samples are at the end of the range in the lane's centre, or at the stop. Random samples would never hit a stop exactly.
- **l‴ is not matched.** It is part of the paper's node, but a quintic has no coefficient left for it.
- **Cycles by samples, not time.** 200 by default, so that the same seed gives the same run.
- **When a cycle fails**, the car waits. The paper does not say what happens.

## Configuration

`./le run configs/hsl_rrt_star.conf hsl_rrt_star.cycle_iterations=50`. All fields: [`proto/planners/hsl_rrt_star.proto`](../../le_planners/proto/planners/hsl_rrt_star.proto), or `./le describe hsl_rrt_star`.

| Field | Default | What it does |
|---|---|---|
| `range`, `goal_distance` | 50, 40 | a cycle samples this far ahead, and a solution must get this far, in metres |
| `drive`, `view` | 5, 35 | the car drives this far between two cycles, and sees obstacles this far ahead |
| `cycle_iterations`, `cycle_seconds` | 200, 0 | samples in a cycle; above 0: also a time limit |
| `use_history` | true | start from the last solution |
| `max_stalls` | 20 | give up after this many cycles in a row without a solution |
| `neighbor_radius` | `range` / 2 | the neighbours of a node, in SL (half the reference length, as in the paper) |
| `lateral_variance` | half the lane width | the variance of a sample's l, in m² (as in the paper) |
| `goal_bias` | 0.05 | the share of goal samples |
| `min_edge` | 3 | the shortest edge to or from a sample, along the road |
| `turning_radius`, `margin` | 5, 0.2 | the tightest curve, and the distance to keep from obstacles |
| `check_step` | 0.5 | metres along the road between checks of a curve |
| `length_weight`, `smooth_weight`, `obstacle_weight`, `lane_weight` | 1, 100, 5, 0.1 | the weights of equation 2 |
| `safe_distance` | 1.5 | an obstacle closer than this costs |

## Limits

- **A path, not a trajectory.** No speeds and no times: the paper's NMPC speed planner (section IV) is not implemented. The demos show the car following the path.
- **Everything else stands still.** Moving traffic needs times along the path.
- **Forward only.** A gap must be long enough to drive into. For a tight one, see [Hybrid A*](hybrid_astar.md).
- **No comparison with the paper's baselines.** The lattice planner and Apollo's EM planner are not here, so the results above say nothing about them.
- **The road and the lane are given.** Which lane to drive in, and where to stop, is the job of a behaviour planner.
- **Collision checks every 0.5 m** along the road, not over the area swept between them.

## Source

| File | What it holds |
|---|---|
| [`le_planners/algo/hsl_rrt_star.hpp`](../../le_planners/algo/hsl_rrt_star.hpp) | the algorithm: the cycles, the tree, the cost |
| [`le_planners/algo/frenet.hpp`](../../le_planners/algo/frenet.hpp) | the reference line, SL to XY and back |
| [`le_planners/algo/quintic.hpp`](../../le_planners/algo/quintic.hpp) | the curve between two nodes |
| [`le_planners/planners/hsl_rrt_star_planner.cpp`](../../le_planners/planners/hsl_rrt_star_planner.cpp) | the planner: config, the obstacles seen so far, metrics |
| [`le_planners/io/road.cpp`](../../le_planners/io/road.cpp), [`proto/road.proto`](../../le_planners/proto/road.proto) | roads |
| [`tests/algo/hsl_rrt_star_test.cpp`](../../tests/algo/hsl_rrt_star_test.cpp) | `TreeStaysValidThroughRewiring`, `BestCostNeverIncreasesInACycle`, `HistoryReplaysTheRestOfTheLastSolution`, `HistoryThatANewObstacleBlocksIsRejected`, and more |
| [`tests/algo/frenet_test.cpp`](../../tests/algo/frenet_test.cpp) | `SlToXyAndBackIsTheSame`, `HeadingAndCurvatureOfAPathMatchItsPoints`, and the quintic's tests |
