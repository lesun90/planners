#include "le_planners/viz/rerun_listener.hpp"

#include <glog/logging.h>
#include <rerun.hpp>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <numbers>
#include <sstream>

namespace le_planners::viz
{
    namespace
    {
        rerun::Color Palette(const int i)
        {
            static const rerun::Color kColors[] = {{230, 25, 75},  {60, 180, 75},  {0, 130, 200}, {245, 130, 48},
                                                   {145, 30, 180}, {70, 240, 240}, {240, 50, 230}, {128, 128, 0}};
            return kColors[static_cast<std::size_t>(i) % (sizeof(kColors) / sizeof(kColors[0]))];
        }

        std::vector<rerun::Vec2D> Closed(const Polygon& p)
        {
            std::vector<rerun::Vec2D> pts;
            for(const auto& v : p.Vertices())
                pts.emplace_back(static_cast<float>(v[0]), static_cast<float>(v[1]));
            if(!pts.empty())
                pts.push_back(pts.front());
            return pts;
        }

        std::vector<rerun::Vec2D> Circle(const Disc& d, const int n = 32)
        {
            std::vector<rerun::Vec2D> pts;
            for(int i = 0; i <= n; ++i)
            {
                const double a = 2 * std::numbers::pi * i / n;
                pts.emplace_back(static_cast<float>(d.x + d.radius * std::cos(a)), static_cast<float>(d.y + d.radius * std::sin(a)));
            }
            return pts;
        }

        bool InContainer()
        {
            std::error_code ec;
            return std::filesystem::exists("/.dockerenv", ec);
        }

        class RerunListener : public PlannerListener
        {
        public:
            RerunListener(const RerunOptions& opt, const std::string& app_id) : rec_(app_id), opt_(opt)
            {
                rerun::Error err;
                if(opt.mode == "spawn")
                    err = rec_.spawn();
                else if(opt.mode == "connect")
                    err = rec_.connect_tcp(opt.address);
                else if(opt.mode == "save")
                {
                    std::error_code ec;
                    std::filesystem::create_directories(std::filesystem::path(opt.save_path).parent_path(), ec);
                    err = rec_.save(opt.save_path);
                }
                if(err.is_err())
                    throw ConfigError("rerun (" + opt.mode + "): " + err.description);
                LOG(INFO) << "rerun: " << opt.mode << (opt.mode == "connect" ? " " + opt.address : "")
                          << (opt.mode == "save" ? " " + opt.save_path : "");
            }

            ~RerunListener() override { FlushAll(); }

            void OnScene(const Scene& scene, const std::vector<Vehicle*>& vehicles) override
            {
                std::vector<std::vector<rerun::Vec2D>> obs, walls, goals;
                for(const auto& p : scene.obstacles)
                    obs.push_back(Closed(p));
                for(const auto& p : scene.walls)
                    walls.push_back(Closed(p));
                for(const auto& g : scene.goals)
                    goals.push_back(Circle(g));
                rec_.log_static("world/scene/obstacles", rerun::LineStrips2D(obs).with_colors(rerun::Color(120, 120, 120)));
                rec_.log_static("world/scene/walls", rerun::LineStrips2D(walls).with_colors(rerun::Color(80, 80, 80)));
                std::vector<rerun::Color> gc;
                for(std::size_t i = 0; i < goals.size(); ++i)
                    gc.push_back(Palette(static_cast<int>(i)));
                rec_.log_static("world/scene/goals", rerun::LineStrips2D(goals).with_colors(gc));
                for(std::size_t r = 0; r < scene.starts.size(); ++r)
                {
                    std::vector<std::vector<rerun::Vec2D>> body;
                    if(r < vehicles.size() && vehicles[r])
                        for(const auto& p : vehicles[r]->Footprint(scene.starts[r]))
                            body.push_back(Closed(p));
                    else
                        body.push_back(Circle({scene.starts[r][0], scene.starts[r][1], 0.5}));
                    rec_.log_static("world/scene/starts/robot_" + std::to_string(r),
                                    rerun::LineStrips2D(body).with_colors(Palette(static_cast<int>(r))));
                }
            }

            void OnRoadmap(const algo::Roadmap& rm, const std::string& kind) override
            {
                std::vector<std::vector<rerun::Vec2D>> edges;
                std::vector<rerun::Vec2D>              nodes;
                for(int i = 0; i < rm.NumRegions(); ++i)
                {
                    const auto& r = rm.regions[static_cast<std::size_t>(i)];
                    nodes.emplace_back(static_cast<float>(r.center[0]), static_cast<float>(r.center[1]));
                    for(const int k : r.neighbors)
                        if(k > i)
                        {
                            const auto& c = rm.regions[static_cast<std::size_t>(k)].center;
                            edges.push_back({{static_cast<float>(r.center[0]), static_cast<float>(r.center[1])},
                                             {static_cast<float>(c[0]), static_cast<float>(c[1])}});
                        }
                }
                rec_.log_static("world/abstraction/edges", rerun::LineStrips2D(edges).with_colors(rerun::Color(200, 200, 120)));
                rec_.log_static("world/abstraction/nodes", rerun::Points2D(nodes).with_radii(0.15f));
                rec_.log_static("world/abstraction", rerun::TextDocument(kind + " roadmap: " + std::to_string(rm.NumRegions()) + " regions"));
            }

            void OnTreeEdge(const int robot, const Point2& a, const Point2& b) override
            {
                auto& buf = edges_[robot];
                buf.push_back({{static_cast<float>(a[0]), static_cast<float>(a[1])}, {static_cast<float>(b[0]), static_cast<float>(b[1])}});
                if(static_cast<int>(buf.size()) >= opt_.tree_batch)
                    Flush(robot);
            }

            void OnDiscretePaths(const algo::Roadmap& rm, const algo::MultiAgentPaths& paths) override
            {
                for(std::size_t r = 0; r < paths.size(); ++r)
                {
                    std::vector<rerun::Vec2D> strip;
                    for(const int region : paths[r])
                    {
                        const auto& c = rm.regions[static_cast<std::size_t>(region)].center;
                        strip.emplace_back(static_cast<float>(c[0]), static_cast<float>(c[1]));
                    }
                    rec_.log_static("world/planner/discrete/robot_" + std::to_string(r),
                                    rerun::LineStrips2D({strip}).with_colors(Palette(static_cast<int>(r))));
                }
            }

            void OnFinish(const PlannerResult& res, const std::vector<Vehicle*>& vehicles) override
            {
                FlushAll();
                std::ostringstream summary;
                summary << res.planner << ": " << ToString(res.status) << " in " << res.seconds << " s\n";
                for(const auto& [k, v] : res.metrics.values)
                    summary << k << " = " << v << "\n";
                rec_.log_static("metrics/summary", rerun::TextDocument(summary.str()));

                // Static path of every robot, then an animation on the "step" timeline.
                std::size_t steps = 0;
                for(std::size_t r = 0; r < res.solution.robots.size(); ++r)
                {
                    const auto&               t = res.solution.robots[r];
                    std::vector<rerun::Vec2D> strip;
                    for(const auto& c : t.cfgs)
                        strip.emplace_back(static_cast<float>(c[0]), static_cast<float>(c[1]));
                    rec_.log_static("world/solution/robot_" + std::to_string(r) + "/path",
                                    rerun::LineStrips2D({strip}).with_colors(Palette(static_cast<int>(r))).with_radii(0.08f));
                    steps = std::max(steps, t.cfgs.size());
                }
                for(std::size_t i = 0; i < steps; ++i)
                {
                    rec_.set_time_sequence("step", static_cast<int64_t>(i));
                    for(std::size_t r = 0; r < res.solution.robots.size(); ++r)
                    {
                        const auto& t = res.solution.robots[r];
                        if(t.cfgs.empty())
                            continue;
                        const std::size_t k = std::min(i, t.cfgs.size() - 1);
                        std::vector<std::vector<rerun::Vec2D>> body;
                        if(r < vehicles.size() && vehicles[r])
                            for(const auto& p : vehicles[r]->FootprintOfState(t.states[k]))
                                body.push_back(Closed(p));
                        else
                        {
                            const auto& c = t.cfgs[k];
                            body.push_back(Circle({c[0], c[1], 1.0}, 16));
                            body.push_back({{static_cast<float>(c[0]), static_cast<float>(c[1])},
                                            {static_cast<float>(c[0] + 2 * std::cos(c[2])), static_cast<float>(c[1] + 2 * std::sin(c[2]))}});
                        }
                        rec_.log("world/robots/robot_" + std::to_string(r) + "/body",
                                 rerun::LineStrips2D(body).with_colors(Palette(static_cast<int>(r))).with_radii(0.1f));
                    }
                    for(const auto& track : res.tracks)
                    {
                        if(track.cfgs.empty())
                            continue;
                        const auto& c = track.cfgs[std::min(i, track.cfgs.size() - 1)];
                        std::vector<std::vector<rerun::Vec2D>> body;
                        for(const auto& p : track.shape)
                            body.push_back(Closed(p.Transformed(c)));
                        rec_.log("world/objects/" + track.name + "/body", rerun::LineStrips2D(body).with_colors(rerun::Color(255, 200, 0)));
                    }
                }
            }

        private:
            void Flush(const int robot)
            {
                auto& buf = edges_[robot];
                if(buf.empty())
                    return;
                rec_.set_time_sequence("expansion", batch_);
                rec_.log("world/planner/tree/robot_" + std::to_string(robot) + "/batch_" + std::to_string(batch_),
                         rerun::LineStrips2D(buf).with_colors(Palette(robot)).with_radii(0.03f));
                ++batch_;
                buf.clear();
            }
            void FlushAll()
            {
                for(auto& [r, buf] : edges_)
                    Flush(r);
            }

            rerun::RecordingStream                                       rec_;
            RerunOptions                                                 opt_;
            std::map<int, std::vector<std::vector<rerun::Vec2D>>>        edges_;
            int64_t                                                      batch_ = 0;
        };
    }

    std::unique_ptr<PlannerListener> MakeRerunListener(const RerunOptions& in, const std::string& app_id)
    {
        RerunOptions opt = in;
        if(opt.mode.empty() || opt.mode == "none")
            return nullptr;
        if(opt.mode == "spawn" && InContainer())
            throw ConfigError("--viz=spawn cannot open a viewer inside a container; run the Rerun viewer on the host and use "
                              "--viz=connect, or record with --viz=save");
        if(opt.mode != "spawn" && opt.mode != "connect" && opt.mode != "save")
            throw ConfigError("unknown --viz mode '" + opt.mode + "' (none | spawn | connect | save)");
        if(opt.mode == "connect" && opt.address.empty())
        {
            const char* env = std::getenv("LE_RERUN_ADDR");
            opt.address     = env ? env : "127.0.0.1:9876";
        }
        return std::make_unique<RerunListener>(opt, app_id);
    }
}
