#pragma once
// The run, iteration by iteration, for the web viewer (scripts/le_viewer.html,
// ./le run --viz): a PlannerListener and the debug drawing sink
// (algo/debug_draw.hpp) that write one file, out/runs/<name>/trace.jsonl.
//
// JSON Lines: one event per line, an array whose first element says what it
// is. Points are flat [x0, y0, x1, y1, ...]; a polygon is one such array.
//
//   ["run", {"planner": name, "seed": n}]
//   ["scene", {"min": [x, y], "max": [x, y], "obstacles": [poly...], "walls": [poly...],
//              "goals": [[x, y, r]...], "starts": [[x, y, theta]...], "robots": [parts...],
//              parking lots only (each key is left out when empty):
//              "kinds": [kind per obstacle], "markings": [polyline...],
//              "labels": [[x, y, text]...], "parked": [parts...] (parked cars; their
//              footprints are not in "obstacles"),
//              "goal_poses": [[x, y, theta, [region]]...]}]
//   ["roadmap", kind, [nodes x, y...], [edges i, j...]]
//   ["i", n]                          iteration n: what follows belongs to it. Written
//                                     before an iteration's first event (an iteration
//                                     without events has none), and with every write
//   ["e", robot, ax, ay, bx, by]      a tree edge a -> b
//   ["ep", robot, [points]]           a tree edge that is a curve, a -> ... -> b
//                                     (an "x" with its two ends removes it)
//   ["x", robot, ax, ay, bx, by]      that edge is gone (rewiring)
//   ["best", robot, cost, [path]]     anytime planners: a better path
//   ["layers", [name...]]             the debug layers, in the order to list them
//   ["d", layer, "p"|"l"|"s", [points]]   debug drawing: points, a line, a polyline
//   ["d", layer, "c", [x, y], radius]     a circle
//   ["d", layer, "t", [x, y], text]       a label
//   ["note", text]                    what the iteration did
//   ["v", key, value]                 a fact about the iteration
//   ["ctx", key, value]               what holds from now on ("" removes it)
//   ["discrete", robot, [path]]       discrete planners: a robot's path on the roadmap
//   ["result", {"planner", "status", "seconds", "length", "metrics": {...}}]
//   ["solution", {"dt": s, "robots": [{"cfgs": [x, y, theta...], "frames": [parts per step]}],
//                 "objects": [{"name", "height", "lift": [z per step], "frames": [[poly...] per step]}]}]
//   ["detail_end", n]                 the drawings, notes and values stop after iteration n-1
//
// The tree is always complete. The details (drawings, notes, values) stop
// when they reach `detail_bytes`: a long run of a fast planner (RRT* does
// 100,000 iterations a second) would otherwise write gigabytes that nobody
// steps through.
//
// A robot's look, "parts", is its solids (Vehicle::VisualParts), the body
// first: [[shape, x, y, z, yaw, length, width, height, name]...], shape "b" a
// box, "w" a wheel (axis along the part's local y), "c" an upright cylinder.
//
// Before the first "i" is the setup (iteration 0). The file is written in
// pieces as the run goes (every 100 ms, and before a pause), so a viewer can
// follow it live; every piece ends with a whole line.

#include "le_planners/algo/debug_draw.hpp"
#include "le_planners/planning/planner.hpp"

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <string_view>

namespace le_planners::viz
{
    class TraceWriter final : public PlannerListener, public algo::debug::Sink
    {
    public:
        /// Creates (truncates) `path` and becomes the debug drawing sink.
        /// Throws ConfigError if the file cannot be written.
        explicit TraceWriter(const std::string& path, std::size_t detail_bytes = kDefaultDetailBytes);

        static constexpr std::size_t kDefaultDetailBytes = std::size_t{16} << 20;
        /// Writes what is left, and stops being the debug drawing sink.
        ~TraceWriter() override;
        TraceWriter(const TraceWriter&)            = delete;
        TraceWriter& operator=(const TraceWriter&) = delete;

        /// Writes the events so far to the file.
        void Flush();

        /// What runs: the first line, before OnScene.
        void OnRun(std::string_view planner, std::uint64_t seed);

        void OnScene(const Scene& scene, const std::vector<Vehicle*>& vehicles) override;
        void OnIteration() override;
        void OnRoadmap(const algo::Roadmap& rm, const std::string& kind) override;
        void OnTreeEdge(int robot, const Point2& from, const Point2& to) override;
        void OnTreeEdgePath(int robot, const std::vector<Point2>& points) override;
        void OnTreeEdgeRemoved(int robot, const Point2& from, const Point2& to) override;
        void OnBestPath(int robot, const std::vector<Point2>& path, double cost) override;
        void OnDiscretePaths(const algo::Roadmap& rm, const algo::MultiAgentPaths& paths) override;
        void OnFinish(const PlannerResult& res, const std::vector<Vehicle*>& vehicles) override;

        void Draw(const algo::debug::Shape& shape) override;
        void Note(std::string_view text) override;
        void Value(std::string_view key, std::string_view value, bool sticky) override;
        void Layers(std::span<const std::string_view> names) override;

    private:
        // Builders of one line, into buf_. Hold mutex_.
        void Num(double v);
        void Str(std::string_view s);
        void Points(std::span<const Point2> pts);
        void Poly(const Polygon& p);
        void Polys(const std::vector<Polygon>& ps);
        /// A vehicle's look: [["b"|"w"|"c", x, y, z, yaw, length, width, height, name]...].
        void Parts(const std::vector<VisualPart>& parts);
        void Edge(char kind, int robot, const Point2& a, const Point2& b);
        /// True if a detail may be written; ends the details once they are too many.
        bool DetailAllowed();
        void WriteOut();
        /// Writes ["i", n] for the current iteration, if not yet.
        void Mark();

        std::mutex                            mutex_;
        std::FILE*                            file_ = nullptr;
        std::string                           path_;
        std::string                           buf_;
        long                                  iterations_ = 0;
        long                                  marked_     = 0;  // the last ["i", n] written
        std::size_t                           detail_bytes_;    // the budget
        std::size_t                           detail_written_ = 0;
        bool                                  detail_ended_   = false;
        std::chrono::steady_clock::time_point last_write_ = std::chrono::steady_clock::now();
    };
}
