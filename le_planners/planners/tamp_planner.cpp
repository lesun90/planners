// Action-and-motion planner (JETAI'16) adapter: planners tamp (mode "new"), tamp_smap and tamp_one.
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/tamp.pb.h"
#include "le_planners/tamp/tamp_planner.hpp"
#include "le_planners/tamp/tamp_robot.hpp"

#include <glog/logging.h>

#include <fstream>
#include <sstream>
#include <utility>

namespace le_planners::planners
{
    class TampPlannerAdapter : public Planner
    {
    public:
        TampPlannerAdapter(const google::protobuf::Message& options, std::string mode) : mode_(std::move(mode))
        {
            config::TampConfig d;
            d.set_search_alias("seq-opt-fdss-1");
            d.set_domain_file("data/tamp/domain.pddl");
            opt_ = ResolveOptions(options, d);
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            if(!p.config.scene().has_tamp())
                throw ConfigError("tamp planners need a `scene { tamp { problem_file: ... } }` section");
            const auto start = std::chrono::steady_clock::now();
            auto problem = tamp::LoadProblem(p.resolve_path(p.config.scene().tamp().problem_file()));

            std::ifstream     dom(p.resolve_path(opt_.domain_file()));
            std::stringstream domain;
            domain << dom.rdbuf();
            tamp::TampOptions o{.mode = tamp::ParseMode(mode_), .domain_pddl = domain.str()};

            tamp::TampPlanner planner(std::move(problem),
                                      std::make_unique<tamp::FastDownward>(opt_.fast_downward(), opt_.search_alias()), o);
            if(!ctx.listeners.Empty())
                planner.on_edge = [&ctx](const Point2& a, const Point2& b) { ctx.listeners.OnTreeEdge(0, a, b); };
            const auto status = planner.Run(ctx.termination, ctx.rng);
            for(const auto& [k, v] : planner.GetMetrics().values)
                ctx.metrics.Set(k, v);

            // Robot trajectory + one track per object (world poses at every step).
            algo::TeamSolution sol;
            sol.robots.emplace_back();
            const auto& prob  = planner.GetProblem();
            std::vector<Track> tracks(prob.objects.size());
            for(std::size_t i = 0; i < prob.objects.size(); ++i)
            {
                tracks[i].name  = "object_" + std::to_string(i);
                tracks[i].shape = {prob.objects[i].shape};
            }
            for(const auto& step : planner.Solution())
            {
                sol.robots[0].cfgs.push_back({step.state[0], step.state[1], step.state[2]});
                sol.robots[0].states.push_back(step.state);
                for(std::size_t i = 0; i < prob.objects.size(); ++i)
                    tracks[i].cfgs.push_back(planner.ObjectPose(step.state, static_cast<int>(i), step.attached));
            }
            return Finish("tamp_" + mode_, status, std::move(sol), p, ctx, start,
                          [&tracks](PlannerResult& r)
                          {
                              r.tracks = std::move(tracks);
                              r.robot_shapes.push_back({tamp::TampRobot().BoxNoAttachment()});
                          });
        }

    private:
        std::string        mode_;  // new | smap | one
        config::TampConfig opt_;
    };

    struct TampNew : TampPlannerAdapter
    {
        explicit TampNew(const google::protobuf::Message& o) : TampPlannerAdapter(o, "new") {}
    };
    struct TampSmap : TampPlannerAdapter
    {
        explicit TampSmap(const google::protobuf::Message& o) : TampPlannerAdapter(o, "smap") {}
    };
    struct TampOne : TampPlannerAdapter
    {
        explicit TampOne(const google::protobuf::Message& o) : TampPlannerAdapter(o, "one") {}
    };
}

LE_REGISTER_PLANNER(le_planners::planners::TampNew, le_planners::config::TampConfig,
                    "tamp", "Action-and-motion planning guided by PDDL plans (JETAI'16)")
LE_REGISTER_PLANNER(le_planners::planners::TampSmap, le_planners::config::TampConfig,
                    "tamp_smap", "TAMP, SMAP variant")
LE_REGISTER_PLANNER(le_planners::planners::TampOne, le_planners::config::TampConfig,
                    "tamp_one", "TAMP, single fixed action plan variant")
