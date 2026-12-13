// Action-and-motion planner (JETAI'16) adapter: planners tamp (mode "new"), tamp_smap and tamp_one.
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/planners/tamp.pb.h"
#include "le_planners/tamp/tamp_planner.hpp"
#include "le_planners/tamp/tamp_robot.hpp"

#include <glog/logging.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <tuple>
#include <utility>

namespace le_planners::planners
{
    namespace
    {
        /// The TAMP robot of the JETAI'16 figures: a body on four wheels (the
        /// front ones steer) and, at the top of its front, an arm that ends in
        /// the round plate that picks objects up. State (x, y, theta, v, psi).
        std::vector<VisualPart> TampRobotLook(const State& s)
        {
            const auto   d  = tamp::TampRobot().Dims();
            const double th = s[2], psi = s.size() > 4 ? s[4] : 0.0;
            const double c = std::cos(th), sn = std::sin(th);
            const auto   at = [&](const double lx, const double ly) {
                return std::pair{s[0] + c * lx - sn * ly, s[1] + sn * lx + c * ly};
            };
            const double top = d.wheel_radius + 0.5 * d.body_height;  // the top of the body
            const double low = 0.5 * d.wheel_radius;                 // its bottom, clear of the floor
            std::vector<VisualPart> parts;
            const auto box = [&](const char* name, const double x0, const double x1, const double w, const double z0,
                                 const double z1) {
                const auto [x, y] = at(0.5 * (x0 + x1), 0);
                parts.push_back({.name = name, .shape = VisualPart::Shape::kBox, .x = x, .y = y, .z = 0.5 * (z0 + z1),
                                 .yaw = th, .length = x1 - x0, .width = w, .height = z1 - z0});
            };
            box("body", -d.wheel_radius, d.body_length, d.body_width, low, top);
            box("arm", d.body_length, d.body_length + d.attach_length, d.attach_width, top - d.attach_height, top);
            const auto [gx, gy] = at(d.body_length + d.attach_length + d.attach_radius, 0);
            parts.push_back({.name = "gripper", .shape = VisualPart::Shape::kCylinder, .x = gx, .y = gy,
                             .z = top - 0.5 * d.attach_height, .yaw = th, .length = 2 * d.attach_radius,
                             .width = 2 * d.attach_radius, .height = d.attach_height});
            const double wy = 0.5 * d.body_width + 0.5 * d.wheel_height;
            for(const auto& [name, lx, ly, turn] : {std::tuple{"wheel_back_left", 0.0, wy, 0.0},
                                                    std::tuple{"wheel_back_right", 0.0, -wy, 0.0},
                                                    std::tuple{"wheel_front_left", d.body_length, wy, psi},
                                                    std::tuple{"wheel_front_right", d.body_length, -wy, psi}})
            {
                const auto [x, y] = at(lx, ly);
                parts.push_back({.name = name, .shape = VisualPart::Shape::kWheel, .x = x, .y = y,
                                 .z = d.wheel_radius, .yaw = th + turn, .length = 2 * d.wheel_radius,
                                 .width = d.wheel_height, .height = 2 * d.wheel_radius});
            }
            return parts;
        }
    }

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
            // A carried object hangs under the arm's plate (as in the paper's figures).
            const auto   dims   = tamp::TampRobot().Dims();
            const double lifted = dims.wheel_radius + 0.5 * dims.body_height - dims.attach_height - kObjectHeight;
            for(std::size_t i = 0; i < prob.objects.size(); ++i)
            {
                tracks[i].name   = "object_" + std::to_string(i);
                tracks[i].shape  = {prob.objects[i].shape};
                tracks[i].height = kObjectHeight;
            }
            for(const auto& step : planner.Solution())
            {
                sol.robots[0].cfgs.push_back({step.state[0], step.state[1], step.state[2]});
                sol.robots[0].states.push_back(step.state);
                for(std::size_t i = 0; i < prob.objects.size(); ++i)
                {
                    tracks[i].cfgs.push_back(planner.ObjectPose(step.state, static_cast<int>(i), step.attached));
                    tracks[i].lift.push_back(static_cast<int>(i) == step.attached ? lifted : 0.0);
                }
            }
            return Finish("tamp_" + mode_, status, std::move(sol), p, ctx, start,
                          [&tracks](PlannerResult& r)
                          {
                              r.tracks = std::move(tracks);
                              r.robot_looks.push_back(TampRobotLook);
                          });
        }

    private:
        static constexpr double kObjectHeight = 1.0;  // display only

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
