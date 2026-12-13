// Waypoint following inside tubes (waypoint-following paper).
#include "le_planners/algo/follow_tube.hpp"
#include "le_planners/robots/snake.hpp"
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/follow.pb.h"

#include <glog/logging.h>

namespace le_planners::planners
{
    /// Waypoint following inside tubes (waypoint-following paper).
    class FollowPlanner : public Planner
    {
    public:
        explicit FollowPlanner(const google::protobuf::Message& options)
        {
            config::FollowConfig d;
            d.set_reach_tolerance(1.0);
            d.set_weight_base(100000000.0);
            d.set_select_penalty(0.99);
            d.set_prob_select_nearest(0.9);
            d.set_extend_min_steps(40);
            d.set_extend_max_steps(80);
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "follow", true);
            WireMetrics(p, ctx);
            if(!p.config.scene().has_follow())
                throw ConfigError("follow needs a `scene { follow { ... waypoints ... } }` section");
            const auto start = std::chrono::steady_clock::now();
            std::vector<algo::Disc> wps;
            for(const auto& w : p.config.scene().follow().waypoints())
                wps.push_back({w.x(), w.y(), w.radius()});
            double min_step = 0.5;
            if(const auto* snake = dynamic_cast<const SnakeVehicle*>(p.vehicles[0].get()))
                min_step = snake->MinDistOneStep();
            algo::FollowTube<Vehicle> planner(*p.vehicles[0], wps,
                                              {.reach_tolerance     = opt_.reach_tolerance(),
                                               .weight_base         = opt_.weight_base(),
                                               .select_penalty      = opt_.select_penalty(),
                                               .prob_select_nearest = opt_.prob_select_nearest(),
                                               .extend_min_steps    = opt_.extend_min_steps(),
                                               .extend_max_steps    = opt_.extend_max_steps(),
                                               .min_dist_one_step   = min_step});
            planner.observer  = TreeEdges(ctx, 0);
            const auto status = planner.Run(ctx.termination, ctx.rng);
            ctx.metrics.Set("Vertices", planner.GetTree().Size());
            return Finish("follow", status, OneRobot(planner.Solution()), p, ctx, start);
        }

    private:
        config::FollowConfig opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::FollowPlanner, le_planners::config::FollowConfig,
                    "follow", "Waypoint following inside tubes")
