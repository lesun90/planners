# INTERACT: task and motion planning with dynamics (JETAI 2016)

A car with a gripper must move objects between rooms: drive to an object, pick it up, carry it through doors, set it down in a room's depot. A classical planner (fast-downward, on a PDDL domain) knows the order of the actions. A motion tree knows what the car can drive. INTERACT grows the motion tree in the hybrid space of the car and the objects, groups the tree by discrete state (where the car is, what it carries, where each object is), and asks the classical planner for a plan from each new group. An action that the tree fails to carry out costs more, so the next plans avoid it.

![INTERACT: the car picks up an object, carries it through a door to another room's depot, and fetches the next](../media/tamp/tamp.gif)

| SMAP, the comparison of [JETAI16] | One plan, never revised |
|---|---|
| [![SMAP mode on Prob2x2_Obj2_3, seed 2](../media/tamp_smap/tamp_smap.png)](../media/tamp_smap/tamp_smap.gif) | [![Mode one on Prob2x2_Obj2_2](../media/tamp_one/tamp_one.png)](../media/tamp_one/tamp_one.gif) |

Click a picture for its GIF. [`scripts/media/capture.py`](../../scripts/media/capture.py) made all three from the runs below.

## Run it

fast-downward must be installed; the Docker image has it at `/opt/fast-downward`.

```bash
./le run configs/tamp.conf --viz         # INTERACT, 6 rooms, 4 objects
./le run configs/tamp_smap.conf --viz    # SMAP mode, seed 2
./le run configs/tamp_one.conf --viz     # one action plan
./le run configs/tamp.conf --viz scene.tamp.problem_file=data/tamp/Prob2x2_Obj2_1.txt   # 4 rooms, 2 objects
```

| Demo | Problem | Time | Iterations |
|---|---|---|---|
| `tamp` | `Prob3x2_Obj4_1` | 1.75 s | 124 |
| `tamp_smap` | `Prob2x2_Obj2_3`, seed 2 | 3.3 s | 179 |
| `tamp_one` | `Prob2x2_Obj2_2` | 0.35 s | 484 |

The `tamp` demo is a pick-and-place task over a grid of rooms, like Fig. 1 of [JETAI16]. The viewer shows the action being worked on and the current plan as context; a problem file ([`data/tamp/`](../../data/tamp/)) lists the rooms, doors, objects and obstacles.

## How it works

[`tamp/tamp_planner.cpp`](../../le_planners/tamp/tamp_planner.cpp).

**The hybrid state** is the car's state (x, y, heading, speed, steering angle) plus each object's pose. The car is a second-order car with a pick-up point at its front ([`tamp/tamp_robot.cpp`](../../le_planners/tamp/tamp_robot.cpp)). A carried object moves with it.

**The discrete state** is the car's room, the object it carries, and each object's room: `DiscreteState`. [`tamp/pddl.cpp`](../../le_planners/tamp/pddl.cpp) writes it as a PDDL problem for the domain [`data/tamp/domain.pddl`](../../data/tamp/domain.pddl), with four actions: move, pick up, move with an object, release. Each action has a cost.

**The decomposition** ([`tamp/decomposition.cpp`](../../le_planners/tamp/decomposition.cpp)): depots and doors are regions, the free space around them is triangulated, and A* over the regions gives the cost of driving from a region toward a room through a door.

**The groups.** Tree vertices with the same discrete state form a group, the paper's Γ_q. A new group asks fast-downward for a plan from its state ([`tamp/classical_planner.cpp`](../../le_planners/tamp/classical_planner.cpp)). Inside a group, vertices are split again by decomposition region, the region groups Γ_⟨q,r⟩, each with the A* cost toward the plan's first action.

One iteration of mode `new`, `Expand`:

1. **Select a group:** the lowest plan cost⁴ · 1.1^(times selected): `SelectGroup`.
2. **Work on the plan's first action** for 100 to 200 rounds. Each round picks a target in the action's room, depot or door, and the vertex nearest to it in the cheapest region group (whose cost then grows by 1.75), or one of the group's 50 newest vertices one time in five: `SelectTargetAndVertex`. The car drives toward the target for 40 to 80 steps: `ExpandFrom`. A pick-up or a release happens when the car reaches the object or the depot.
3. **If the action got done,** the new vertices fall into a new group, which inherits the rest of the plan.
4. **If not,** the action's cost doubles, and the group asks for a new plan. If 10 rounds reached no new region, the region groups' costs grow by 1.75¹⁰ and the group is dropped.

The query is solved when a vertex's discrete state meets the goal: every object in its room.

**The modes** (`tamp`, `tamp_smap`, `tamp_one` share the code):

- `new` is INTERACT, as above.
- `smap` follows SMAP (Plaku and Hager, 2010), the comparison of [JETAI16]: each group keeps the first actions of its plans, and a group and an action are drawn at random by utility, with no region groups.
- `one` computes one plan at the start and works through its actions in order. It never replans, so a plan whose first action cannot be driven fails: on `Prob2x2_Obj2_1` it cannot succeed.

## Paper

E. Plaku and D. Le. *Interactive Search for Action and Motion Planning with Dynamics.* Journal of Experimental & Theoretical Artificial Intelligence 28, 2016. [PDF](../papers/PaperJETAI16.pdf), the authors' accepted manuscript.

| In [JETAI16] | In the code |
|---|---|
| 2.1 Discrete task specification, PDDL | [`data/tamp/domain.pddl`](../../data/tamp/domain.pddl), `PddlEncoder` |
| 3.1 Workspace decomposition | `Decomposition`, `PathCost` |
| 3.2 Motion tree in the hybrid space | `Vertex`, `AddVertex`, `ExpandFrom` |
| 4 Equivalence groups Γ_q and region groups Γ_⟨q,r⟩ (Fig. 5) | `Group`, `RegionGroup`, `GroupsAddVertex` |
| 4.1 Group selection | `SelectGroup`, `SelectRegionGroup`, the penalties |
| 4.2 Overall expansion; Algorithm 1 INTERACT | `Expand`, `TampPlanner::Run` |
| Algorithm 2 ExpandTree | `ExpandFrom` |
| Fig. 8, INTERACT against SMAP | mode `smap` |

## Configuration

All fields: [`proto/planners/tamp.proto`](../../le_planners/proto/planners/tamp.proto), or `./le describe tamp`. The search constants (steps, penalties) are in the source.

| Field | Default | What it does |
|---|---|---|
| `fast_downward` | `$LE_FAST_DOWNWARD`, else `/opt/fast-downward` | path to `fast-downward.py` |
| `search_alias` | `seq-opt-fdss-1` | the fast-downward portfolio; the paper also uses `seq-opt-fdss-2` and a satisficing one |
| `domain_file` | `data/tamp/domain.pddl` | the PDDL domain |

## Limits

- **fast-downward is called often**, and each call writes PDDL files and starts a process. Each call has its own 60 s limit, and the run checks its clock only between calls, so a run can go over its time limit by up to a minute.
- **One robot.** The domain has one car, one gripper.
- **Known, static rooms and obstacles.** Objects move only when carried.
- **No tests.** The TAMP code has no unit tests; the demos are its only checks.
- **Not optimal.** The plan's cost is the classical planner's, not the length driven.

## Source

| File | What it holds |
|---|---|
| [`le_planners/tamp/tamp_planner.cpp`](../../le_planners/tamp/tamp_planner.cpp) | INTERACT and the two other modes |
| [`le_planners/tamp/decomposition.cpp`](../../le_planners/tamp/decomposition.cpp) | rooms, doors, depots; A* region costs |
| [`le_planners/tamp/classical_planner.cpp`](../../le_planners/tamp/classical_planner.cpp) | calls fast-downward, reads its plan |
| [`le_planners/tamp/pddl.cpp`](../../le_planners/tamp/pddl.cpp), [`action.hpp`](../../le_planners/tamp/action.hpp) | discrete states to PDDL, plans to actions |
| [`le_planners/tamp/problem.cpp`](../../le_planners/tamp/problem.cpp) | reads a problem file |
| [`le_planners/tamp/tamp_robot.cpp`](../../le_planners/tamp/tamp_robot.cpp) | the car with a gripper |
| [`le_planners/planners/tamp_planner.cpp`](../../le_planners/planners/tamp_planner.cpp) | the planner: config, modes, viewer |
