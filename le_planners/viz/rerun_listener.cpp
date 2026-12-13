#include "le_planners/viz/rerun_listener.hpp"

#include <arpa/inet.h>
#include <glog/logging.h>
#include <netdb.h>
#include <netinet/in.h>
#include <rerun.hpp>
#include <sys/socket.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <map>
#include <mutex>
#include <numbers>
#include <set>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <utility>

namespace le_planners::viz
{
    namespace
    {
        /// Rerun's connect_tcp takes a numeric "ip:port" and does no name lookup,
        /// so "host.docker.internal:9876" (the default in Docker) must be resolved
        /// here. A numeric address is returned unchanged.
        std::string ResolveAddress(const std::string& address)
        {
            const auto colon = address.rfind(':');
            if(colon == std::string::npos || address.front() == '[')
                return address;
            const std::string host = address.substr(0, colon);
            in_addr           ip{};
            if(inet_pton(AF_INET, host.c_str(), &ip) == 1)
                return address;
            addrinfo  hints{};
            addrinfo* found = nullptr;
            hints.ai_family = AF_INET;
            if(const int rc = getaddrinfo(host.c_str(), nullptr, &hints, &found); rc != 0 || found == nullptr)
                throw ConfigError("rerun (connect): cannot resolve host '" + host + "' of " + address + ": " +
                                  gai_strerror(rc));
            char text[INET_ADDRSTRLEN] = {};
            inet_ntop(AF_INET, &reinterpret_cast<const sockaddr_in*>(found->ai_addr)->sin_addr, text, sizeof(text));
            freeaddrinfo(found);
            return std::string(text) + address.substr(colon);
        }

        rerun::Color Palette(const int i)
        {
            static const rerun::Color kColors[] = {{230, 25, 75},  {60, 180, 75},  {0, 130, 200}, {245, 130, 48},
                                                   {145, 30, 180}, {70, 240, 240}, {240, 50, 230}, {128, 128, 0}};
            return kColors[static_cast<std::size_t>(i) % (sizeof(kColors) / sizeof(kColors[0]))];
        }

        // ---- The look of the papers' figures (ICAPS'17, JAIR'18) and of the
        // original OpenGL viewer: a slate floor, obstacles extruded 2 high, cars
        // with a pearl body on red wheels, goals as black discs labelled in yellow.
        constexpr double kObstacleHeight = 2.0;  // the original: ground top + 2
        constexpr double kGroundDepth    = 0.5;
        const rerun::Color kGround{92, 108, 128};
        const rerun::Color kObstacle{152, 124, 136};
        const rerun::Color kGoal{25, 25, 25};
        const rerun::Color kLabel{255, 224, 0};
        const rerun::Color kBody{240, 228, 228};
        const rerun::Color kWheel{150, 25, 35};
        const rerun::Color kHeading{30, 60, 230};
        const rerun::Color kObject{230, 180, 40};
        const rerun::Color kRoadmap{40, 90, 200};
        // Heights of the line overlays, so that they lie on the floor.
        constexpr float kRoadmapZ = 0.05f, kTreeZ = 0.1f, kPathZ = 0.15f;
        // Widths of the thin overlays in screen points (a negative radius), so
        // that they stay visible from far away.
        constexpr float kTreeWidth = -0.75f, kRoadmapWidth = -0.75f, kRoadmapNode = -2.5f;

        rerun::Position3D P3(const double x, const double y, const double z)
        {
            return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
        }

        using V3 = std::array<double, 3>;

        /// Flat-shaded triangle mesh.
        class Mesh
        {
        public:
            /// Adds a convex face (vertices in order around it), turned so that
            /// its normal points to the side of `outward`.
            void Face(std::vector<V3> pts, const V3& outward)
            {
                if(pts.size() < 3)
                    return;
                V3 n = Cross(Sub(pts[1], pts[0]), Sub(pts[2], pts[0]));
                if(Dot(n, outward) < 0)
                {
                    std::reverse(pts.begin(), pts.end());
                    n = {-n[0], -n[1], -n[2]};
                }
                const double len = std::sqrt(Dot(n, n));
                if(len <= 0)
                    return;
                const auto base = static_cast<std::uint32_t>(pos_.size());
                for(const auto& p : pts)
                {
                    pos_.push_back(P3(p[0], p[1], p[2]));
                    nrm_.emplace_back(static_cast<float>(n[0] / len), static_cast<float>(n[1] / len),
                                      static_cast<float>(n[2] / len));
                }
                for(std::uint32_t i = 1; i + 1 < pts.size(); ++i)
                    tri_.emplace_back(base, base + i, base + i + 1);
            }

            /// A polygon (any simple polygon) extruded from z0 to z1.
            void Prism(std::vector<Point2> poly, const double z0, const double z1, const bool bottom)
            {
                if(poly.size() < 3)
                    return;
                if(geometry::Polygon(poly).SignedArea() < 0)
                    std::reverse(poly.begin(), poly.end());
                for(std::size_t i = 0; i < poly.size(); ++i)
                {
                    const auto& a = poly[i];
                    const auto& b = poly[(i + 1) % poly.size()];
                    Face({{a[0], a[1], z0}, {b[0], b[1], z0}, {b[0], b[1], z1}, {a[0], a[1], z1}},
                         {b[1] - a[1], a[0] - b[0], 0});  // right of a->b: outside of a CCW polygon
                }
                for(const auto& [i, j, k] : EarClip(poly))
                {
                    Face({{poly[i][0], poly[i][1], z1}, {poly[j][0], poly[j][1], z1}, {poly[k][0], poly[k][1], z1}},
                         {0, 0, 1});
                    if(bottom)
                        Face({{poly[i][0], poly[i][1], z0}, {poly[j][0], poly[j][1], z0}, {poly[k][0], poly[k][1], z0}},
                             {0, 0, -1});
                }
            }

            /// A box of the given extents centred on the origin.
            void Box(const double lx, const double ly, const double lz)
            {
                Prism(geometry::Polygon::FromBox(-lx / 2, -ly / 2, lx / 2, ly / 2).Vertices(), -lz / 2, lz / 2, true);
            }

            /// A wheel: a cylinder of radius r and thickness t along y, centred on the origin.
            void Wheel(const double r, const double t, const int n = 20)
            {
                const auto at = [&](const int i, const double y) {
                    const double a = 2 * std::numbers::pi * i / n;
                    return V3{r * std::cos(a), y, r * std::sin(a)};
                };
                std::vector<V3> left, right;
                for(int i = 0; i < n; ++i)
                {
                    const V3 mid = at(i, 0), next = at(i + 1, 0);
                    Face({at(i, -t / 2), at(i + 1, -t / 2), at(i + 1, t / 2), at(i, t / 2)},
                         {mid[0] + next[0], 0, mid[2] + next[2]});
                    left.push_back(at(i, -t / 2));
                    right.push_back(at(i, t / 2));
                }
                Face(left, {0, -1, 0});
                Face(right, {0, 1, 0});
            }

            [[nodiscard]] bool Empty() const { return tri_.empty(); }

            [[nodiscard]] rerun::Mesh3D Build(const rerun::Color& color) const
            {
                return rerun::Mesh3D(pos_)
                    .with_vertex_normals(nrm_)
                    .with_triangle_indices(tri_)
                    .with_albedo_factor(rerun::components::AlbedoFactor(color.rgba));
            }

        private:
            static V3     Sub(const V3& a, const V3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
            static double Dot(const V3& a, const V3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
            static V3     Cross(const V3& a, const V3& b)
            {
                return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
            }

            /// Triangles of a counter-clockwise simple polygon (ear clipping).
            static std::vector<std::array<std::size_t, 3>> EarClip(const std::vector<Point2>& p)
            {
                const auto cross = [&](const std::size_t a, const std::size_t b, const std::size_t c) {
                    return (p[b][0] - p[a][0]) * (p[c][1] - p[a][1]) - (p[b][1] - p[a][1]) * (p[c][0] - p[a][0]);
                };
                std::vector<std::size_t>                 idx(p.size());
                std::vector<std::array<std::size_t, 3>> out;
                for(std::size_t i = 0; i < p.size(); ++i)
                    idx[i] = i;
                while(idx.size() > 3)
                {
                    bool clipped = false;
                    for(std::size_t i = 0; i < idx.size() && !clipped; ++i)
                    {
                        const std::size_t a = idx[(i + idx.size() - 1) % idx.size()], b = idx[i],
                                          c = idx[(i + 1) % idx.size()];
                        if(cross(a, b, c) <= 1e-12)
                            continue;  // reflex or flat corner
                        bool inside = false;
                        for(const std::size_t q : idx)
                            if(q != a && q != b && q != c && cross(a, b, q) >= 0 && cross(b, c, q) >= 0 &&
                               cross(c, a, q) >= 0)
                            {
                                inside = true;
                                break;
                            }
                        if(inside)
                            continue;
                        out.push_back({a, b, c});
                        idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(i));
                        clipped = true;
                    }
                    if(!clipped)  // degenerate input: close the rest as a fan
                    {
                        for(std::size_t i = 1; i + 1 < idx.size(); ++i)
                            out.push_back({idx[0], idx[i], idx[i + 1]});
                        return out;
                    }
                }
                out.push_back({idx[0], idx[1], idx[2]});
                return out;
            }

            std::vector<rerun::Position3D>                pos_;
            std::vector<rerun::Vector3D>                  nrm_;
            std::vector<rerun::components::TriangleIndices> tri_;
        };

        std::vector<Point2> CirclePoints(const Disc& d, const int n = 40)
        {
            std::vector<Point2> pts;
            for(int i = 0; i < n; ++i)
            {
                const double a = 2 * std::numbers::pi * i / n;
                pts.push_back({d.x + d.radius * std::cos(a), d.y + d.radius * std::sin(a)});
            }
            return pts;
        }

        /// One polyline. (LineStrips3D({points}) would make each point a strip of its own.)
        rerun::LineStrips3D OneStrip(std::vector<rerun::Position3D> points)
        {
            return rerun::LineStrips3D(std::vector<std::vector<rerun::Position3D>>{std::move(points)});
        }

        rerun::Transform3D Pose(const double x, const double y, const double z, const double yaw)
        {
            return rerun::Transform3D::from_translation_rotation(
                {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)},
                rerun::datatypes::RotationAxisAngle({0, 0, 1}, rerun::datatypes::Angle::radians(static_cast<float>(yaw))));
        }

        bool InContainer()
        {
            std::error_code ec;
            return std::filesystem::exists("/.dockerenv", ec);
        }

        rerun::components::TextLogLevel Level(const google::LogSeverity s)
        {
            switch(s)
            {
            case google::GLOG_INFO:
                return rerun::components::TextLogLevel::Info;
            case google::GLOG_WARNING:
                return rerun::components::TextLogLevel::Warning;
            case google::GLOG_ERROR:
                return rerun::components::TextLogLevel::Error;
            default:
                return rerun::components::TextLogLevel::Critical;
            }
        }

        /// The same data to one or two sinks: the viewer, and a recording file.
        class Streams
        {
        public:
            void Add(rerun::RecordingStream&& s) { streams_.push_back(std::move(s)); }

            template <typename... Ts>
            void Log(const std::string_view path, const Ts&... data) const
            {
                for(const auto& s : streams_)
                    s.log(path, data...);
            }
            template <typename... Ts>
            void LogStatic(const std::string_view path, const Ts&... data) const
            {
                for(const auto& s : streams_)
                    s.log_static(path, data...);
            }
            /// The time of the next Log calls, on the "time" timeline (seconds).
            void SetTime(const double seconds) const
            {
                for(const auto& s : streams_)
                    s.set_time_seconds("time", seconds);
            }
            void Flush() const
            {
                for(const auto& s : streams_)
                    s.flush_blocking();
            }

        private:
            std::vector<rerun::RecordingStream> streams_;
        };

        class RerunListener : public Visualizer, public google::LogSink
        {
        public:
            RerunListener(const RerunOptions& opt, const std::string& app_id) : opt_(opt)
            {
                rerun::RecordingStream live(app_id, opt.recording_id);
                Check(opt.mode == "spawn"     ? live.spawn()
                      : opt.mode == "connect" ? live.connect_tcp(ResolveAddress(opt.address))
                                              : Save(live, opt.save_path));
                streams_.Add(std::move(live));
                if(opt.mode != "save" && !opt.also_save.empty())
                {
                    // A second stream with the same ids: the file holds the same recording.
                    rerun::RecordingStream file(app_id, opt.recording_id);
                    Check(Save(file, opt.also_save));
                    streams_.Add(std::move(file));
                }
                LOG(INFO) << "rerun: " << opt.mode << (opt.mode == "connect" ? " " + opt.address : "")
                          << (opt.mode == "save" ? " " + opt.save_path : "")
                          << (opt.also_save.empty() || opt.mode == "save" ? "" : ", recording " + opt.also_save);
                const auto start = std::chrono::steady_clock::now();
                clock_           = opt.clock ? opt.clock : [start]
                {
                    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
                };
                google::AddLogSink(this);
            }

            ~RerunListener() override
            {
                google::RemoveLogSink(this);
                std::lock_guard lock(mutex_);
                FlushEdges();
            }

            // ---- glog: every message goes to the Log panel, at its time.
            void send(const google::LogSeverity severity, const char* /*full_filename*/, const char* base_filename,
                      const int line, const google::LogMessageTime& /*time*/, const char* message,
                      const std::size_t message_len) override
            {
                std::lock_guard lock(mutex_);
                FlushEdges();  // the tree as it is when the message is written
                streams_.SetTime(clock_());
                streams_.Log("log", rerun::TextLog(std::string(base_filename) + ":" + std::to_string(line) + "  " +
                                                   std::string(message, message_len))
                                        .with_level(Level(severity)));
            }

            void OnScene(const Scene& scene, const std::vector<Vehicle*>& vehicles) override
            {
                std::lock_guard lock(mutex_);
                streams_.LogStatic("world", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);
                // The floor reaches under the boundary walls, which lie outside the grid.
                Mesh ground;
                auto lo = scene.Min(), hi = scene.Max();
                for(const auto& w : scene.walls)
                    for(const auto& v : w.Vertices())
                    {
                        lo = {std::min(lo[0], v[0]), std::min(lo[1], v[1])};
                        hi = {std::max(hi[0], v[0]), std::max(hi[1], v[1])};
                    }
                ground.Prism(geometry::Polygon::FromBox(lo[0], lo[1], hi[0], hi[1]).Vertices(), -kGroundDepth, 0, true);
                hidden_at_ = rerun::components::Translation3D(static_cast<float>((lo[0] + hi[0]) / 2),
                                                              static_cast<float>((lo[1] + hi[1]) / 2),
                                                              static_cast<float>(-kGroundDepth / 2));
                streams_.LogStatic("world/scene/ground", ground.Build(kGround));

                Mesh obstacles, walls;
                for(const auto& p : scene.obstacles)
                    obstacles.Prism(p.Vertices(), 0, kObstacleHeight, false);
                for(const auto& p : scene.walls)
                    walls.Prism(p.Vertices(), 0, kObstacleHeight, false);
                if(!obstacles.Empty())
                    streams_.LogStatic("world/scene/obstacles", obstacles.Build(kObstacle));
                if(!walls.Empty())
                    streams_.LogStatic("world/scene/walls", walls.Build(kObstacle));

                Mesh                            goals;
                std::vector<rerun::Position3D> at;
                std::vector<rerun::Text>       names;
                for(std::size_t i = 0; i < scene.goals.size(); ++i)
                {
                    const auto& g = scene.goals[i];
                    goals.Prism(CirclePoints(g), 0.01, 0.06, false);
                    at.push_back(P3(g.x, g.y, 0.4));
                    names.emplace_back("G" + std::to_string(i));
                }
                if(!goals.Empty())
                {
                    streams_.LogStatic("world/scene/goals", goals.Build(kGoal));
                    streams_.LogStatic("world/scene/goals/labels", rerun::Points3D(at)
                                                                       .with_labels(names)
                                                                       .with_colors(kLabel)
                                                                       .with_radii(0.05f)
                                                                       .with_show_labels(true));
                }

                // The robots at their starts, at time 0.
                streams_.SetTime(0);
                for(std::size_t r = 0; r < scene.starts.size(); ++r)
                {
                    const auto& c = scene.starts[r];
                    if(r < vehicles.size() && vehicles[r])
                    {
                        State s = vehicles[r]->GetState();
                        s[0] = c[0], s[1] = c[1], s[2] = c[2];
                        LogParts(static_cast<int>(r), vehicles[r]->VisualParts(s));
                    }
                }
            }

            void OnIteration() override
            {
                std::lock_guard lock(mutex_);
                FlushEdges();  // the last iteration's edges, before the next one starts
            }

            void OnRoadmap(const algo::Roadmap& rm, const std::string& kind) override
            {
                std::lock_guard                             lock(mutex_);
                std::vector<std::vector<rerun::Position3D>> edges;
                std::vector<rerun::Position3D>              nodes;
                for(int i = 0; i < rm.NumRegions(); ++i)
                {
                    const auto& r = rm.regions[static_cast<std::size_t>(i)];
                    nodes.push_back(P3(r.center[0], r.center[1], kRoadmapZ));
                    for(const int k : r.neighbors)
                        if(k > i)
                        {
                            const auto& c = rm.regions[static_cast<std::size_t>(k)].center;
                            edges.push_back({P3(r.center[0], r.center[1], kRoadmapZ), P3(c[0], c[1], kRoadmapZ)});
                        }
                }
                streams_.LogStatic("world/abstraction/edges", rerun::LineStrips3D(edges).with_colors(kRoadmap).with_radii(kRoadmapWidth));
                streams_.LogStatic("world/abstraction/nodes", rerun::Points3D(nodes).with_colors(kRoadmap).with_radii(kRoadmapNode));
                streams_.LogStatic("world/abstraction",
                                   rerun::TextDocument(kind + " roadmap: " + std::to_string(rm.NumRegions()) + " regions"));
            }

            void OnTreeEdge(const int robot, const Point2& a, const Point2& b) override
            {
                std::lock_guard lock(mutex_);
                const rerun::Position3D from = P3(a[0], a[1], kTreeZ), to = P3(b[0], b[1], kTreeZ);
                auto&                   tree = trees_[robot];
                tree.Add(from, to);
                if(tree.rewires)
                    return;  // drawn by the next snapshot
                auto& buf = edges_[robot];
                buf.push_back({from, to});
                if(static_cast<int>(buf.size()) >= opt_.tree_batch)
                    FlushEdges();
            }

            void OnTreeEdgeRemoved(const int robot, const Point2& a, const Point2& b) override
            {
                std::lock_guard lock(mutex_);
                auto& tree = trees_[robot];
                if(!tree.rewires)
                {
                    // From now on this tree is drawn as snapshots: the rows logged
                    // so far cannot lose an edge.
                    FlushEdges();
                    tree.StartRewiring();
                    edges_[robot].clear();
                }
                tree.Remove(P3(a[0], a[1], kTreeZ), P3(b[0], b[1], kTreeZ));
            }

            void OnBestPath(const int robot, const std::vector<Point2>& path, const double cost) override
            {
                std::lock_guard lock(mutex_);
                FlushEdges();
                streams_.SetTime(clock_());
                std::vector<rerun::Position3D> strip;
                for(const auto& q : path)
                    strip.push_back(P3(q[0], q[1], kPathZ));
                int& k = best_count_[robot];
                LogShown("world/planner/best/robot_" + std::to_string(robot), k++,
                         OneStrip(std::move(strip)).with_colors(Palette(robot)).with_radii(0.12f));
                streams_.Log("progress/best_cost/robot_" + std::to_string(robot), rerun::Scalar(cost));
            }

            void OnDiscretePaths(const algo::Roadmap& rm, const algo::MultiAgentPaths& paths) override
            {
                std::lock_guard lock(mutex_);
                for(std::size_t r = 0; r < paths.size(); ++r)
                {
                    std::vector<rerun::Position3D> strip;
                    for(const int region : paths[r])
                    {
                        const auto& c = rm.regions[static_cast<std::size_t>(region)].center;
                        strip.push_back(P3(c[0], c[1], kPathZ));
                    }
                    streams_.LogStatic("world/planner/discrete/robot_" + std::to_string(r),
                                       OneStrip(std::move(strip)).with_colors(Palette(static_cast<int>(r))).with_radii(0.1f));
                }
            }

            void OnFinish(const PlannerResult& res, const std::vector<Vehicle*>& vehicles) override
            {
                std::lock_guard lock(mutex_);
                FlushEdges(/*final=*/true);
                std::ostringstream summary;
                summary << res.planner << ": " << le_planners::ToString(res.status) << " in " << res.seconds << " s\n";
                if(!res.cost_trace.empty())
                    summary << "first solution: " << res.cost_trace.front().seconds << " s, cost "
                            << res.cost_trace.front().cost << "\nbest cost: " << res.cost_trace.back().cost << " ("
                            << res.cost_trace.size() << (res.cost_trace.size() == 1 ? " improvement)\n" : " improvements)\n");
                for(const auto& [k, v] : res.metrics.values)
                    summary << k << " = " << v << "\n";
                streams_.LogStatic("result", rerun::TextDocument(summary.str()));

                // Static path of every robot; PlaySolution drives the robots along them.
                std::size_t steps = 0;
                for(std::size_t r = 0; r < res.solution.robots.size(); ++r)
                {
                    const auto&                    t = res.solution.robots[r];
                    std::vector<rerun::Position3D> strip;
                    for(const auto& c : t.cfgs)
                        strip.push_back(P3(c[0], c[1], kPathZ));
                    streams_.LogStatic("world/solution/robot_" + std::to_string(r) + "/path",
                                       OneStrip(std::move(strip)).with_colors(Palette(static_cast<int>(r))).with_radii(0.15f));
                    steps = std::max(steps, t.cfgs.size());
                }
                result_   = res;
                vehicles_ = vehicles;
                steps_    = steps;
                end_      = clock_();
            }

            void PlaySolution(const std::function<bool()>& stop) override
            {
                if(steps_ == 0)
                    return;
                const bool live   = opt_.mode != "save" && opt_.step_seconds > 0;
                const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(opt_.step_seconds));
                // On the timeline, the solution plays after the planning, one step
                // every step_seconds (0.05 s when it is logged at once).
                const double dt = opt_.step_seconds > 0 ? opt_.step_seconds : 0.05;
                if(live)
                    std::cout << "\nplaying the solution (" << steps_ << " steps, "
                              << static_cast<int>(static_cast<double>(steps_) * opt_.step_seconds) << " s)"
                              << (opt_.page.empty() ? std::string(" in the viewer") : " at " + opt_.page)
                              << "\nCtrl-C skips to the end." << std::endl;
                auto next    = std::chrono::steady_clock::now();
                bool skipped = false;
                for(std::size_t i = 0; i < steps_; ++i)
                {
                    {
                        std::lock_guard lock(mutex_);
                        streams_.SetTime(end_ + static_cast<double>(i) * dt);
                        LogStep(i);
                    }
                    if(live && !skipped)
                    {
                        if(stop())
                            skipped = true;  // the rest at once: the recording stays complete
                        else
                            std::this_thread::sleep_until(next += period);
                    }
                }
                streams_.Flush();
            }

        private:
            static rerun::Error Save(rerun::RecordingStream& s, const std::string& path)
            {
                std::error_code ec;
                std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
                return s.save(path);
            }
            void Check(const rerun::Error& err) const
            {
                if(err.is_err())
                    throw ConfigError("rerun (" + opt_.mode + "): " + err.description);
            }

            /// Poses of every robot and object at solution step `i`.
            void LogStep(const std::size_t i)
            {
                const auto& res      = result_;
                const auto& vehicles = vehicles_;
                for(std::size_t r = 0; r < res.solution.robots.size(); ++r)
                {
                    const auto& t = res.solution.robots[r];
                    if(t.cfgs.empty())
                        continue;
                    const std::size_t k = std::min(i, t.cfgs.size() - 1);
                    const auto&       c = t.cfgs[k];
                    if(r < vehicles.size() && vehicles[r])
                    {
                        State s = k < t.states.size() ? t.states[k] : vehicles[r]->GetState();
                        if(k >= t.states.size())
                            s[0] = c[0], s[1] = c[1], s[2] = c[2];
                        LogParts(static_cast<int>(r), vehicles[r]->VisualParts(s));
                    }
                    else
                    {
                        State s = k < t.states.size() ? t.states[k] : State{c[0], c[1], c[2]};
                        if(r < res.robot_looks.size() && res.robot_looks[r])
                            LogParts(static_cast<int>(r), res.robot_looks[r](s));
                        else
                            LogPlaceholder(static_cast<int>(r), c);
                    }
                }
                for(const auto& track : res.tracks)
                {
                    if(track.cfgs.empty())
                        continue;
                    const std::size_t k    = std::min(i, track.cfgs.size() - 1);
                    const auto&       c    = track.cfgs[k];
                    const std::string path = "world/objects/" + track.name;
                    if(logged_.insert(path).second)
                    {
                        Mesh m;
                        for(const auto& p : track.shape)
                            m.Prism(p.Vertices(), 0, track.height, true);
                        streams_.LogStatic(path, m.Build(kObject));
                    }
                    streams_.Log(path, Pose(c[0], c[1], k < track.lift.size() ? track.lift[k] : 0.0, c[2]));
                }
            }

            /// Places the parts of robot `r` at the current time. A part's mesh is
            /// logged once, in its own frame; then only its pose changes.
            void LogParts(const int r, const std::vector<VisualPart>& parts)
            {
                const std::string robot = "world/robots/robot_" + std::to_string(r);
                for(std::size_t i = 0; i < parts.size(); ++i)
                {
                    const auto&       p    = parts[i];
                    const std::string path = robot + "/" + p.name;
                    if(logged_.insert(path).second)
                    {
                        Mesh m;
                        if(p.shape == VisualPart::Shape::kWheel)
                            m.Wheel(p.length / 2, p.width);
                        else if(p.shape == VisualPart::Shape::kCylinder)
                        {
                            std::vector<Point2> ring;
                            for(int a = 0; a < 24; ++a)
                                ring.push_back({0.5 * p.length * std::cos(2 * std::numbers::pi * a / 24),
                                                0.5 * p.width * std::sin(2 * std::numbers::pi * a / 24)});
                            m.Prism(std::move(ring), -p.height / 2, p.height / 2, true);
                        }
                        else
                            m.Box(p.length, p.width, p.height);
                        streams_.LogStatic(path, m.Build(p.shape == VisualPart::Shape::kWheel ? kWheel : kBody));
                        if(i == 0)  // the first part carries the heading arrow and the robot's number
                        {
                            const float top = static_cast<float>(p.height / 2);
                            streams_.LogStatic(path + "/heading",
                                               rerun::Arrows3D::from_vectors({{static_cast<float>(p.length / 2), 0, 0}})
                                                   .with_origins({{0, 0, top + 0.05f}})
                                                   .with_colors(kHeading)
                                                   .with_radii(0.08f));
                            streams_.LogStatic(path + "/label", rerun::Points3D({{0, 0, top + 0.6f}})
                                                                    .with_labels({std::to_string(r)})
                                                                    .with_colors(Palette(r))
                                                                    .with_radii(0.05f)
                                                                    .with_show_labels(true));
                        }
                    }
                    streams_.Log(path, Pose(p.x, p.y, p.z, p.yaw));
                }
            }

            /// A robot with neither a Vehicle nor a look: a 2 x 1 box on wheels at `c`.
            void LogPlaceholder(const int r, const Cfg& c)
            {
                LogParts(r, BoxesOnWheels({Polygon::FromBox(-1, -0.5, 1, 0.5).Transformed(c)}, c[2]));
            }

            /// The edges of one robot's tree, for trees that rewire: they are drawn
            /// whole, as snapshots, once an edge has gone.
            struct TreeEdgeSet
            {
                using Edge = std::array<rerun::Position3D, 2>;  // from, to

                std::vector<Edge> edges;  // index = the order they came in
                std::vector<bool> alive;
                std::unordered_multimap<std::uint64_t, std::size_t> by_end;  // key of `to` -> index, once it rewires
                std::size_t num_alive = 0;
                bool        rewires   = false;  // an edge has gone: draw snapshots
                bool        dirty     = false;  // changed since the last snapshot
                double      last_snapshot = -1e300;
                int         snapshots     = 0;

                static std::uint64_t Key(const rerun::Position3D& p)
                {
                    std::uint32_t x = 0, y = 0;
                    std::memcpy(&x, &p.xyz.xyz[0], sizeof x);
                    std::memcpy(&y, &p.xyz.xyz[1], sizeof y);
                    return (static_cast<std::uint64_t>(x) << 32) | y;
                }
                static bool Same(const rerun::Position3D& a, const rerun::Position3D& b)
                {
                    return a.xyz.xyz[0] == b.xyz.xyz[0] && a.xyz.xyz[1] == b.xyz.xyz[1];
                }
                void Add(const rerun::Position3D& from, const rerun::Position3D& to)
                {
                    if(rewires)
                        by_end.emplace(Key(to), edges.size());
                    edges.push_back({from, to});
                    alive.push_back(true);
                    ++num_alive;
                    dirty = true;
                }
                /// The index for Remove, built when the first edge goes (a tree
                /// that only grows never pays for it).
                void StartRewiring()
                {
                    rewires = true;
                    by_end.reserve(edges.size());
                    for(std::size_t i = 0; i < edges.size(); ++i)
                        if(alive[i])
                            by_end.emplace(Key(edges[i][1]), i);
                }
                void Remove(const rerun::Position3D& from, const rerun::Position3D& to)
                {
                    const auto [lo, hi] = by_end.equal_range(Key(to));
                    for(auto it = lo; it != hi; ++it)
                        if(alive[it->second] && Same(edges[it->second][0], from) && Same(edges[it->second][1], to))
                        {
                            alive[it->second] = false;
                            by_end.erase(it);
                            --num_alive;
                            dirty = true;
                            return;
                        }
                }
                [[nodiscard]] std::vector<std::vector<rerun::Position3D>> Alive() const
                {
                    std::vector<std::vector<rerun::Position3D>> out;
                    out.reserve(num_alive);
                    for(std::size_t i = 0; i < edges.size(); ++i)
                        if(alive[i])
                            out.push_back({edges[i][0], edges[i][1]});
                    return out;
                }
            };

            /// Logs `data` at <base>/<k> and hides <base>/<k-1>, which it replaces,
            /// at the current time: see the header for why a transform hides it.
            template <typename T>
            void LogShown(const std::string& base, const int k, const T& data)
            {
                const std::string shown = base + "/" + std::to_string(k);
                streams_.Log(shown, data);
                streams_.Log(shown, rerun::Transform3D::from_translation_scale({0, 0, 0}, rerun::components::Scale3D(1.0f)));
                if(k > 0)
                    Hide(base + "/" + std::to_string(k - 1));
            }
            void Hide(const std::string& path)
            {
                streams_.Log(path, rerun::Transform3D::from_translation_scale(hidden_at_, rerun::components::Scale3D(1e-6f)));
            }

            /// Logs the whole tree of a robot that rewires, at most every
            /// snapshot interval (longer for bigger trees, so that a recording
            /// stays small), or now if `force`. Holds mutex_.
            void Snapshot(const int robot, TreeEdgeSet& tree, const bool force)
            {
                const double now      = clock_();
                const double interval = std::max(0.2, static_cast<double>(tree.num_alive) / 50000.0);
                if(!tree.dirty || (!force && now - tree.last_snapshot < interval))
                    return;
                streams_.SetTime(now);
                const std::string base = "world/planner/tree_now/robot_" + std::to_string(robot);
                if(tree.snapshots == 0)  // the rows logged before the first edge went
                    Hide("world/planner/tree/robot_" + std::to_string(robot));
                LogShown(base, tree.snapshots++,
                         rerun::LineStrips3D(tree.Alive()).with_colors(Palette(robot)).with_radii(kTreeWidth));
                tree.dirty         = false;
                tree.last_snapshot = now;
            }

            /// Logs the tree edges added since the last call, one row per robot, at
            /// the current time. The viewer shows every row up to the time cursor,
            /// so the tree grows as the timeline plays. Trees that rewire are
            /// logged as snapshots instead (`final`: the last one now). Holds mutex_.
            void FlushEdges(const bool final = false)
            {
                for(auto& [robot, tree] : trees_)
                    if(tree.rewires)
                        Snapshot(robot, tree, final);
                bool timed = false;
                for(auto& [robot, buf] : edges_)
                {
                    if(buf.empty())
                        continue;
                    if(!timed)
                    {
                        streams_.SetTime(clock_());
                        timed = true;
                    }
                    streams_.Log("world/planner/tree/robot_" + std::to_string(robot),
                                 rerun::LineStrips3D(buf).with_colors(Palette(robot)).with_radii(kTreeWidth));
                    buf.clear();
                }
            }

            RerunOptions                                                 opt_;
            Streams                                                      streams_;
            std::function<double()>                                      clock_;
            std::recursive_mutex                                         mutex_;  // the planner and glog (a LOG inside a locked call re-enters)
            std::map<int, std::vector<std::vector<rerun::Position3D>>>   edges_;
            std::map<int, TreeEdgeSet>                                   trees_;      // every edge, per robot
            std::map<int, int>                                           best_count_;  // best paths logged, per robot
            rerun::components::Translation3D                             hidden_at_{0, 0, -0.25f};  // inside the floor
            std::set<std::string>                                        logged_;  // entities whose mesh is logged
            PlannerResult                                                result_;  // what PlaySolution plays
            std::vector<Vehicle*>                                        vehicles_;
            std::size_t                                                  steps_ = 0;
            double                                                       end_   = 0;  // when planning ended
        };
    }

    std::unique_ptr<Visualizer> MakeRerunListener(const RerunOptions& in, const std::string& app_id)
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
        const auto from_env = [](std::string& value, const char* name) {
            if(const char* env = std::getenv(name); value.empty() && env)
                value = env;
        };
        from_env(opt.recording_id, "LE_RERUN_RECORDING_ID");
        from_env(opt.page, "LE_VIZ_PAGE");
        std::string app = app_id;
        if(const char* env = std::getenv("LE_RERUN_APP_ID"); env && *env)
            app = env;
        return std::make_unique<RerunListener>(opt, app);
    }
}
