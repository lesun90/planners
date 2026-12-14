#include "le_planners/viz/trace_writer.hpp"

#include "le_planners/core/config.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>

namespace le_planners::viz
{
    namespace
    {
        constexpr std::size_t kMaxBuffer = 1 << 20;  // write at the latest at 1 MiB
        constexpr auto        kInterval  = std::chrono::milliseconds(100);

        char KindLetter(const algo::debug::Kind k)
        {
            switch(k)
            {
            case algo::debug::Kind::kPoints:
                return 'p';
            case algo::debug::Kind::kLine:
                return 'l';
            case algo::debug::Kind::kCircle:
                return 'c';
            case algo::debug::Kind::kPath:
                return 's';
            case algo::debug::Kind::kLabel:
                return 't';
            }
            return 'p';
        }
    }

    TraceWriter::TraceWriter(const std::string& path, const std::size_t detail_bytes)
        : path_(path), detail_bytes_(detail_bytes)
    {
        std::error_code ec;
        if(const auto dir = std::filesystem::path(path).parent_path(); !dir.empty())
            std::filesystem::create_directories(dir, ec);
        file_ = std::fopen(path.c_str(), "wb");
        if(file_ == nullptr)
            throw ConfigError("cannot write the trace " + path);
        algo::debug::SetSink(this);
    }

    TraceWriter::~TraceWriter()
    {
        algo::debug::SetSink(nullptr);
        std::lock_guard lock(mutex_);
        WriteOut();
        std::fclose(file_);
    }

    void TraceWriter::Flush()
    {
        std::lock_guard lock(mutex_);
        WriteOut();
    }

    void TraceWriter::Mark()
    {
        if(marked_ != iterations_)
        {
            buf_ += "[\"i\"," + std::to_string(iterations_) + "]\n";
            marked_ = iterations_;
        }
    }

    void TraceWriter::WriteOut()
    {
        Mark();  // a live viewer sees how far the planner is, events or not
        if(!buf_.empty())
        {
            std::fwrite(buf_.data(), 1, buf_.size(), file_);
            std::fflush(file_);
            buf_.clear();
        }
        last_write_ = std::chrono::steady_clock::now();
    }

    void TraceWriter::OnRun(const std::string_view planner, const std::uint64_t seed)
    {
        std::lock_guard lock(mutex_);
        buf_ += "[\"run\",{\"planner\":";
        Str(planner);
        buf_ += ",\"seed\":" + std::to_string(seed) + "}]\n";
    }

    // ---- one line ----------------------------------------------------------

    void TraceWriter::Num(const double v)
    {
        if(!std::isfinite(v))
        {
            buf_ += "null";
            return;
        }
        char       s[32];
        const auto r = std::to_chars(s, s + sizeof s, v, std::chars_format::general, 6);
        buf_.append(s, r.ptr);
    }

    void TraceWriter::Str(const std::string_view s)
    {
        buf_ += '"';
        for(const char c : s)
        {
            switch(c)
            {
            case '"':
                buf_ += "\\\"";
                break;
            case '\\':
                buf_ += "\\\\";
                break;
            case '\n':
                buf_ += "\\n";
                break;
            case '\t':
                buf_ += "\\t";
                break;
            default:
                if(static_cast<unsigned char>(c) < 0x20)
                {
                    char u[8];
                    std::snprintf(u, sizeof u, "\\u%04x", c);
                    buf_ += u;
                }
                else
                    buf_ += c;
            }
        }
        buf_ += '"';
    }

    void TraceWriter::Points(const std::span<const Point2> pts)
    {
        buf_ += '[';
        for(std::size_t i = 0; i < pts.size(); ++i)
        {
            if(i > 0)
                buf_ += ',';
            Num(pts[i][0]);
            buf_ += ',';
            Num(pts[i][1]);
        }
        buf_ += ']';
    }

    void TraceWriter::Poly(const Polygon& p) { Points(p.Vertices()); }

    void TraceWriter::Polys(const std::vector<Polygon>& ps)
    {
        buf_ += '[';
        for(std::size_t i = 0; i < ps.size(); ++i)
        {
            if(i > 0)
                buf_ += ',';
            Poly(ps[i]);
        }
        buf_ += ']';
    }

    void TraceWriter::Parts(const std::vector<VisualPart>& parts)
    {
        buf_ += '[';
        for(std::size_t i = 0; i < parts.size(); ++i)
        {
            const auto& p = parts[i];
            buf_ += i > 0 ? ",[\"" : "[\"";
            buf_ += p.shape == VisualPart::Shape::kWheel ? 'w' : p.shape == VisualPart::Shape::kCylinder ? 'c' : 'b';
            buf_ += '"';
            for(const double v : {p.x, p.y, p.z, p.yaw, p.length, p.width, p.height})
            {
                buf_ += ',';
                Num(v);
            }
            buf_ += ',';
            Str(p.name);
            buf_ += ']';
        }
        buf_ += ']';
    }

    void TraceWriter::Edge(const char kind, const int robot, const Point2& a, const Point2& b)
    {
        std::lock_guard lock(mutex_);
        Mark();
        buf_ += "[\"";
        buf_ += kind;
        buf_ += "\",";
        buf_ += std::to_string(robot);
        for(const double v : {a[0], a[1], b[0], b[1]})
        {
            buf_ += ',';
            Num(v);
        }
        buf_ += "]\n";
    }

    // ---- PlannerListener ---------------------------------------------------

    void TraceWriter::OnScene(const Scene& scene, const std::vector<Vehicle*>& vehicles)
    {
        std::lock_guard lock(mutex_);
        // The bounds take in the boundary walls, which lie outside the grid.
        auto lo = scene.Min(), hi = scene.Max();
        for(const auto& w : scene.walls)
            for(const auto& v : w.Vertices())
            {
                lo = {std::min(lo[0], v[0]), std::min(lo[1], v[1])};
                hi = {std::max(hi[0], v[0]), std::max(hi[1], v[1])};
            }
        buf_ += "[\"scene\",{\"min\":";
        Points(std::span<const Point2>(&lo, 1));
        buf_ += ",\"max\":";
        Points(std::span<const Point2>(&hi, 1));
        // Parked cars are drawn as cars (below), not as their footprints.
        std::vector<bool> parked(scene.obstacles.size(), false);
        for(const std::size_t i : scene.parked_obstacle)
            if(i < parked.size())
                parked[i] = true;
        std::vector<Polygon>     obstacles;
        std::vector<std::string> kinds;
        for(std::size_t i = 0; i < scene.obstacles.size(); ++i)
            if(!parked[i])
            {
                obstacles.push_back(scene.obstacles[i]);
                kinds.push_back(i < scene.obstacle_kinds.size() ? scene.obstacle_kinds[i] : "obstacle");
            }
        buf_ += ",\"obstacles\":";
        Polys(obstacles);
        if(!scene.obstacle_kinds.empty())
        {
            buf_ += ",\"kinds\":[";
            for(std::size_t i = 0; i < kinds.size(); ++i)
            {
                if(i > 0)
                    buf_ += ',';
                Str(kinds[i]);
            }
            buf_ += ']';
        }
        if(!scene.markings.empty())
        {
            buf_ += ",\"markings\":[";
            for(std::size_t i = 0; i < scene.markings.size(); ++i)
            {
                if(i > 0)
                    buf_ += ',';
                Points(scene.markings[i]);
            }
            buf_ += ']';
        }
        if(!scene.labels.empty())
        {
            buf_ += ",\"labels\":[";
            for(std::size_t i = 0; i < scene.labels.size(); ++i)
            {
                buf_ += i > 0 ? ",[" : "[";
                Num(scene.labels[i].first[0]), buf_ += ',', Num(scene.labels[i].first[1]), buf_ += ',';
                Str(scene.labels[i].second);
                buf_ += ']';
            }
            buf_ += ']';
        }
        if(!scene.parked.empty() && !vehicles.empty() && vehicles[0] != nullptr)
        {
            buf_ += ",\"parked\":[";
            for(std::size_t i = 0; i < scene.parked.size(); ++i)
            {
                if(i > 0)
                    buf_ += ',';
                State s = vehicles[0]->GetState();
                if(s.size() < 3)
                    s.resize(3);
                std::fill(s.begin(), s.end(), 0.0);
                s[0] = scene.parked[i][0], s[1] = scene.parked[i][1], s[2] = scene.parked[i][2];
                Parts(vehicles[0]->VisualParts(s));
            }
            buf_ += ']';
        }
        if(!scene.goal_poses.empty())
        {
            buf_ += ",\"goal_poses\":[";
            for(std::size_t i = 0; i < scene.goal_poses.size(); ++i)
            {
                const auto& g = scene.goal_poses[i];
                buf_ += i > 0 ? ",[" : "[";
                Num(g.pose[0]), buf_ += ',', Num(g.pose[1]), buf_ += ',', Num(g.pose[2]), buf_ += ',';
                Points(g.region);
                buf_ += ']';
            }
            buf_ += ']';
        }
        buf_ += ",\"walls\":";
        Polys(scene.walls);
        buf_ += ",\"goals\":[";
        for(std::size_t i = 0; i < scene.goals.size(); ++i)
        {
            const auto& g = scene.goals[i];
            buf_ += i > 0 ? ",[" : "[";
            Num(g.x), buf_ += ',', Num(g.y), buf_ += ',', Num(g.radius);
            buf_ += ']';
        }
        buf_ += "],\"starts\":[";
        for(std::size_t i = 0; i < scene.starts.size(); ++i)
        {
            const auto& c = scene.starts[i];
            buf_ += i > 0 ? ",[" : "[";
            Num(c[0]), buf_ += ',', Num(c[1]), buf_ += ',', Num(c[2]);
            buf_ += ']';
        }
        // Each robot's body at its start.
        buf_ += "],\"robots\":[";
        for(std::size_t r = 0; r < scene.starts.size(); ++r)
        {
            if(r > 0)
                buf_ += ',';
            if(r < vehicles.size() && vehicles[r] != nullptr)
            {
                State s = vehicles[r]->GetState();
                if(s.size() >= 3)
                    s[0] = scene.starts[r][0], s[1] = scene.starts[r][1], s[2] = scene.starts[r][2];
                Parts(vehicles[r]->VisualParts(s));
            }
            else
                buf_ += "[]";
        }
        buf_ += "]}]\n";
        WriteOut();
    }

    void TraceWriter::OnIteration()
    {
        std::lock_guard lock(mutex_);
        ++iterations_;  // its ["i", n] comes with its first event (Mark)
        if(buf_.size() > kMaxBuffer || std::chrono::steady_clock::now() - last_write_ > kInterval)
            WriteOut();
    }

    void TraceWriter::OnRoadmap(const algo::Roadmap& rm, const std::string& kind)
    {
        std::lock_guard lock(mutex_);
        Mark();
        buf_ += "[\"roadmap\",";
        Str(kind);
        buf_ += ",[";
        for(int i = 0; i < rm.NumRegions(); ++i)
        {
            const auto& c = rm.regions[static_cast<std::size_t>(i)].center;
            if(i > 0)
                buf_ += ',';
            Num(c[0]), buf_ += ',', Num(c[1]);
        }
        buf_ += "],[";
        bool first = true;
        for(int i = 0; i < rm.NumRegions(); ++i)
            for(const int k : rm.regions[static_cast<std::size_t>(i)].neighbors)
                if(k > i)
                {
                    buf_ += first ? "" : ",";
                    buf_ += std::to_string(i) + "," + std::to_string(k);
                    first = false;
                }
        buf_ += "]]\n";
    }

    void TraceWriter::OnTreeEdge(const int robot, const Point2& from, const Point2& to) { Edge('e', robot, from, to); }

    void TraceWriter::OnTreeEdgePath(const int robot, const std::vector<Point2>& points)
    {
        if(points.size() < 2)
            return;
        std::lock_guard lock(mutex_);
        Mark();
        buf_ += "[\"ep\"," + std::to_string(robot) + ",";
        Points(points);
        buf_ += "]\n";
    }

    void TraceWriter::OnTreeEdgeRemoved(const int robot, const Point2& from, const Point2& to)
    {
        Edge('x', robot, from, to);
    }

    void TraceWriter::OnBestPath(const int robot, const std::vector<Point2>& path, const double cost)
    {
        std::lock_guard lock(mutex_);
        Mark();
        buf_ += "[\"best\"," + std::to_string(robot) + ",";
        Num(cost);
        buf_ += ',';
        Points(path);
        buf_ += "]\n";
    }

    void TraceWriter::OnDiscretePaths(const algo::Roadmap& rm, const algo::MultiAgentPaths& paths)
    {
        std::lock_guard lock(mutex_);
        Mark();
        for(std::size_t r = 0; r < paths.size(); ++r)
        {
            std::vector<Point2> pts;
            for(const int region : paths[r])
                pts.push_back(rm.regions[static_cast<std::size_t>(region)].center);
            buf_ += "[\"discrete\"," + std::to_string(r) + ",";
            Points(pts);
            buf_ += "]\n";
        }
    }

    void TraceWriter::OnFinish(const PlannerResult& res, const std::vector<Vehicle*>& vehicles)
    {
        std::lock_guard lock(mutex_);
        Mark();
        double length = 0;
        for(const auto& t : res.solution.robots)
            length += t.Length();
        buf_ += "[\"result\",{\"planner\":";
        Str(res.planner);
        buf_ += ",\"status\":";
        Str(ToString(res.status));
        buf_ += ",\"seconds\":";
        Num(res.seconds);
        buf_ += ",\"length\":";
        Num(length);
        buf_ += ",\"metrics\":{";
        bool first = true;
        for(const auto& [k, v] : res.metrics.values)
        {
            buf_ += first ? "" : ",";
            Str(k);
            buf_ += ':';
            Num(v);
            first = false;
        }
        buf_ += "}}]\n";

        // The bodies along the solution, step by step.
        buf_ += "[\"solution\",{\"dt\":0.05,\"robots\":[";
        for(std::size_t r = 0; r < res.solution.robots.size(); ++r)
        {
            const auto& t = res.solution.robots[r];
            Vehicle*    v = r < vehicles.size() ? vehicles[r] : nullptr;
            buf_ += r > 0 ? ",{\"cfgs\":[" : "{\"cfgs\":[";
            for(std::size_t k = 0; k < t.cfgs.size(); ++k)
            {
                buf_ += k > 0 ? "," : "";
                Num(t.cfgs[k][0]), buf_ += ',', Num(t.cfgs[k][1]), buf_ += ',', Num(t.cfgs[k][2]);
            }
            buf_ += "],\"frames\":[";
            const auto look = r < res.robot_looks.size() ? res.robot_looks[r] : nullptr;
            for(std::size_t k = 0; k < t.cfgs.size(); ++k)
            {
                buf_ += k > 0 ? "," : "";
                // The state at step k; a trajectory without states has the cfgs only.
                State s = k < t.states.size() ? t.states[k] : v != nullptr ? v->GetState() : State(3, 0.0);
                if(k >= t.states.size() && s.size() >= 3)
                    s[0] = t.cfgs[k][0], s[1] = t.cfgs[k][1], s[2] = t.cfgs[k][2];
                if(v != nullptr)
                    Parts(v->VisualParts(s));
                else if(look)
                    Parts(look(s));
                else
                    Parts(BoxesOnWheels({Polygon::FromBox(-1, -0.5, 1, 0.5).Transformed(t.cfgs[k])}, t.cfgs[k][2]));
            }
            buf_ += "]}";
        }
        buf_ += "],\"objects\":[";
        for(std::size_t i = 0; i < res.tracks.size(); ++i)
        {
            const auto& track = res.tracks[i];
            buf_ += i > 0 ? ",{\"name\":" : "{\"name\":";
            Str(track.name);
            buf_ += ",\"height\":";
            Num(track.height);
            buf_ += ",\"lift\":[";
            for(std::size_t k = 0; k < track.lift.size(); ++k)
            {
                buf_ += k > 0 ? "," : "";
                Num(track.lift[k]);
            }
            buf_ += "],\"frames\":[";
            for(std::size_t k = 0; k < track.cfgs.size(); ++k)
            {
                buf_ += k > 0 ? "," : "";
                std::vector<Polygon> shape = track.shape;
                for(auto& p : shape)
                    p = p.Transformed(track.cfgs[k]);
                Polys(shape);
            }
            buf_ += "]}";
        }
        buf_ += "]}]\n";
        WriteOut();
    }

    // ---- algo::debug::Sink -------------------------------------------------

    bool TraceWriter::DetailAllowed()
    {
        if(detail_ended_)
            return false;
        if(detail_written_ < detail_bytes_)
            return true;
        detail_ended_ = true;
        Mark();
        buf_ += "[\"detail_end\"," + std::to_string(iterations_) + "]\n";
        return false;
    }

    void TraceWriter::Draw(const algo::debug::Shape& shape)
    {
        std::lock_guard lock(mutex_);
        if(!DetailAllowed())
            return;
        Mark();
        const std::size_t before = buf_.size();
        buf_ += "[\"d\",";
        Str(shape.layer);
        buf_ += ",\"";
        buf_ += KindLetter(shape.kind);
        buf_ += "\",";
        Points(shape.points);
        if(shape.kind == algo::debug::Kind::kCircle)
        {
            buf_ += ',';
            Num(shape.radius);
        }
        else if(shape.kind == algo::debug::Kind::kLabel)
        {
            buf_ += ',';
            Str(shape.text);
        }
        buf_ += "]\n";
        detail_written_ += buf_.size() - before;
    }

    void TraceWriter::Layers(const std::span<const std::string_view> names)
    {
        std::lock_guard lock(mutex_);
        Mark();
        buf_ += "[\"layers\",[";
        for(std::size_t i = 0; i < names.size(); ++i)
        {
            if(i > 0)
                buf_ += ',';
            Str(names[i]);
        }
        buf_ += "]]\n";
    }

    void TraceWriter::Note(const std::string_view text)
    {
        std::lock_guard lock(mutex_);
        if(!DetailAllowed())
            return;
        Mark();
        const std::size_t before = buf_.size();
        buf_ += "[\"note\",";
        Str(text);
        buf_ += "]\n";
        detail_written_ += buf_.size() - before;
    }

    void TraceWriter::Value(const std::string_view key, const std::string_view value, const bool sticky)
    {
        std::lock_guard lock(mutex_);
        // Context is kept whole: it says what holds at every later iteration.
        if(!sticky && !DetailAllowed())
            return;
        Mark();
        const std::size_t before = buf_.size();
        buf_ += sticky ? "[\"ctx\"," : "[\"v\",";
        Str(key);
        buf_ += ',';
        Str(value);
        buf_ += "]\n";
        if(!sticky)
            detail_written_ += buf_.size() - before;
    }
}
