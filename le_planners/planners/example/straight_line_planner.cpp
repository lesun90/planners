// Example planner: steer straight at the goal and stop at the first collision.
// Not a serious planner; it shows the plumbing. `./le new planner foo` makes
// all of the below for you (scripts/templates/planner/). By hand, to add `foo`:
//   1. le_planners/proto/planners/foo.proto: message FooConfig, with the
//      planner's fields (and RobotConfig / AbstractionConfig / SearchConfig if
//      it uses them); add `FooConfig foo = N;` to RunConfig's `planner` oneof.
//   2. A Planner class constructed from that message (ResolveOptions merges it
//      over the defaults), registered with LE_REGISTER_PLANNER under "foo".
//   3. A le_component_library target (alwayslink keeps the registration),
//      listed in le_planners/planners/BUILD.bazel, and configs/foo.conf.
// le_demo checks at startup that each registration matches its oneof member.
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/straight_line.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    class StraightLinePlanner : public Planner
    {
    public:
        explicit StraightLinePlanner(const google::protobuf::Message& options)
        {
            config::StraightLineConfig defaults;
            defaults.set_max_steps(2000);
            opt_ = ResolveOptions(options, defaults);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "straight_line", /*exactly_one=*/true);
            WireMetrics(p, ctx);
            const auto  start = std::chrono::steady_clock::now();
            Vehicle&    v     = *p.vehicles[0];
            const Disc& goal  = p.scene.goals[0];

            algo::Trajectory traj;
            traj.states.push_back(v.GetState());
            traj.cfgs.push_back(v.GetCfg());
            v.StartSteerToStop(ctx.rng);
            PlanStatus status = PlanStatus::kNotSolved;
            for(int i = 0; i < opt_.max_steps(); ++i)
            {
                const Point2 prev = algo::XY(v.GetCfg());
                v.SteerToStop(goal.Center(), ctx.rng);
                v.SimulateOneStep(ctx.rng);
                if(!v.IsStateValid())
                {
                    status = PlanStatus::kFailed;
                    break;
                }
                traj.states.push_back(v.GetState());
                traj.cfgs.push_back(v.GetCfg());
                if(!ctx.listeners.Empty())
                    ctx.listeners.OnTreeEdge(0, prev, algo::XY(v.GetCfg()));
                if(algo::PointDistance(algo::XY(v.GetCfg()), goal.Center()) < goal.radius)
                {
                    status = PlanStatus::kSolved;
                    break;
                }
            }
            LOG(INFO) << "straight_line: " << traj.cfgs.size() << " steps";
            return Finish("straight_line", status, OneRobot(std::move(traj)), p, ctx, start);
        }

    private:
        config::StraightLineConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::StraightLinePlanner, le_planners::config::StraightLineConfig,
                    "straight_line", "Steer straight at the goal (example from docs)")
