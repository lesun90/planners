# Papers

The research planners in le_planners come from these papers. Code comments cite them by tag, for example `[ICAPS17]`. More on each project: <https://work.withduong.com/research/>.

| Tag | Paper | PDF |
|---|---|---|
| **[IROS14]** | D. Le and E. Plaku. *Guiding Sampling-Based Tree Search for Motion Planning with Dynamics via Probabilistic Roadmap Abstractions.* IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2014. [doi:10.1109/IROS.2014.6942563](https://doi.org/10.1109/IROS.2014.6942563) | [le2014.pdf](le2014.pdf) |
| **[JETAI16]** | E. Plaku and D. Le. *Interactive Search for Action and Motion Planning with Dynamics.* Journal of Experimental & Theoretical Artificial Intelligence 28(5), pp. 849–869, 2016. [doi:10.1080/0952813X.2016.1146348](https://doi.org/10.1080/0952813X.2016.1146348) | [PaperJETAI16.pdf](PaperJETAI16.pdf) |
| **[ICAPS17]** | D. Le and E. Plaku. *Cooperative Multi-Robot Sampling-Based Motion Planning with Dynamics.* International Conference on Automated Planning and Scheduling (ICAPS), pp. 513–521, 2017. Best Robotics Paper. [doi:10.1609/icaps.v27i1.13854](https://doi.org/10.1609/icaps.v27i1.13854) | [PaperICAPS17.pdf](PaperICAPS17.pdf) |
| **[JAIR18]** | D. Le and E. Plaku. *Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion Planning.* Journal of Artificial Intelligence Research 63, pp. 361–390, 2018. [doi:10.1613/jair.1.11244](https://doi.org/10.1613/jair.1.11244) | [PaperJAIR18.pdf](PaperJAIR18.pdf) |
| **[RA-L19]** | D. Le and E. Plaku. *Multi-Robot Motion Planning with Dynamics via Coordinated Sampling-Based Expansion Guided by Multi-Agent Search.* IEEE Robotics and Automation Letters 4(2), pp. 1868–1875, 2019. [doi:10.1109/LRA.2019.2898087](https://doi.org/10.1109/LRA.2019.2898087) | at the DOI |
| **[IECON19]** | D. Le, Z. Liu, J. Jin, K. Zhang and B. Zhang. *Historical Improvement Optimal Motion Planning with Model Predictive Trajectory Optimization for On-road Autonomous Vehicle.* Annual Conference of the IEEE Industrial Electronics Society (IECON), pp. 5223–5230, 2019. [doi:10.1109/IECON.2019.8927189](https://doi.org/10.1109/IECON.2019.8927189) | [le2019.pdf](le2019.pdf) |

## Where each paper lives in the code

| Paper | Code | Planner / config |
|---|---|---|
| [IROS14] | `le_planners/algo/region_guided_tree.hpp`, `le_planners/abstraction/prm_abstraction.cpp`, `le_planners/robots/snake.*`, `le_planners/robots/bullet_car.*` | `eplanner` (`configs/eplanner.conf`) |
| [JETAI16] | `le_planners/tamp/` (INTERACT), `le_planners/tamp/decomposition.*`, `data/tamp/domain.pddl` | `tamp`, `tamp_smap`, `tamp_one` |
| [ICAPS17] | `le_planners/algo/cooperative_planner.hpp`, `le_planners/algo/robot_agent.hpp`, `le_planners/algo/coop_astar.hpp` | `coop` (`configs/coop.conf`); original scenes and settings in `configs/coop_icaps17.conf` and `data/multi_robot_icaps17/` |
| [JAIR18] | the [ICAPS17] code, plus `le_planners/algo/sipp.hpp`, `le_planners/planning/pas_search.cpp` (Push and Swap), the PRM seeded per triangle (Algorithm 1), and the Bullet vehicle | `coop`, `coop_sipp`, `coop_pas`, `coop_bullet` |
| [RA-L19] | `le_planners/algo/coordinated_planner.hpp` (coordinated expansion), `le_planners/algo/follow_reserved.hpp` (the route follower of each robot), `le_planners/algo/follow_tube.hpp` (a route follower for one robot alone) | `coord` (`configs/coord.conf`), `follow`, `follow_snake` |
| [IECON19] | `le_planners/algo/hsl_rrt_star.hpp`, `le_planners/algo/frenet.hpp`, `le_planners/algo/quintic.hpp`, `data/road/`: the path planner (section III). The speed planner (section IV) is not implemented | `hsl_rrt_star` (`configs/hsl_rrt_star.conf`, `configs/hsl_lane_change.conf`, `configs/hsl_pull_over.conf`, `configs/hsl_pull_out.conf`) |

The baselines compared in [ICAPS17] and [JAIR18] are `rrt`, `centralized`, `priority` and `priority_rrt`. To rerun such comparisons, use `le_bench` with `benchmarks/multi_robot.conf` (see the main README).

Not covered by a paper:
- `gplanner`, experimental unlabelled planning.
- `discrete`.
