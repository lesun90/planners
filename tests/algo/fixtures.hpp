#pragma once
// Toy inputs used by the algorithm tests. They are deliberately tiny and
// self-contained: they show what you must provide to use le_algo with your
// own robot and your own discrete abstraction.

#include "le_planners/algo/algo.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace le_planners::algo::testing
{
    /// Axis-aligned workspace [0, size]^2 with circular obstacles.
    struct World
    {
        double             size = 20;
        std::vector<Disc>  obstacles;  // x, y, radius

        [[nodiscard]] bool Free(const Point2& p, const double margin = 0) const
        {
            if(p[0] < 0 || p[1] < 0 || p[0] > size || p[1] > size)
                return false;
            return std::none_of(obstacles.begin(), obstacles.end(), [&](const Disc& o)
                                { return PointDistance(p, o.Center()) <= o.radius + margin; });
        }
    };

    /// A holonomic point robot that moves a fixed step towards its target.
    /// It implements the `Vehicle` concept: this is all a robot model needs.
    ///
    /// State layout: {x, y, speed}.
    class PointRobot
    {
    public:
        explicit PointRobot(const World& world, const Point2 start = {1, 1}) : world_(&world)
        {
            s_ = {start[0], start[1], 0};
        }

        // --- state
        [[nodiscard]] State  GetState() const { return s_; }
        void                 SetState(const State& s) { s_ = s; }
        void                 SetStateFromCfg(const Cfg& c) { s_ = {c[0], c[1], 0}; }
        [[nodiscard]] Cfg    GetCfg() const { return {s_[0], s_[1], 0}; }
        [[nodiscard]] double GetSpeed() const { return s_[2]; }

        // --- control: remember where to go and how
        void StartSteerToPosition(Rng&) { stopping_ = false; }
        void StartSteerToStop(Rng&) { stopping_ = true; }
        void SteerToPosition(const Point2& t, Rng&)
        {
            target_   = t;
            stopping_ = false;
        }
        void SteerToStop(const Point2& t, Rng&)
        {
            target_   = t;
            stopping_ = true;
        }
        void SampleControl(Rng& rng)
        {
            target_ = {UniformReal(rng, 0, world_->size), UniformReal(rng, 0, world_->size)};
        }

        // --- simulation: one step of at most `step` towards the target. When
        // stopping, the step shrinks geometrically so the robot comes to rest.
        void SimulateOneStep(Rng&)
        {
            const double dx = target_[0] - s_[0];
            const double dy = target_[1] - s_[1];
            const double d  = std::hypot(dx, dy);
            double       len = stopping_ ? std::min(step, 0.5 * d) : std::min(step, d);
            if(d < 1e-12)
                len = 0;
            if(len > 0)
            {
                s_[0] += dx / d * len;
                s_[1] += dy / d * len;
            }
            s_[2] = len;  // speed = distance per step
        }
        [[nodiscard]] bool IsStateValid() const { return world_->Free({s_[0], s_[1]}, 0.1); }

        // --- sampling and metric
        [[nodiscard]] Cfg SampleCfg(Rng& rng) const
        {
            return {UniformReal(rng, 0, world_->size), UniformReal(rng, 0, world_->size), 0};
        }
        [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const { return std::hypot(a[0] - b[0], a[1] - b[1]); }

        double step = 0.3;

    private:
        const World* world_;
        State        s_;
        Point2       target_{1, 1};
        bool         stopping_ = false;
    };
    static_assert(Vehicle<PointRobot>);

    /// Lattice roadmap: nx * ny regions on a regular grid with 4-connectivity,
    /// region id = i + nx * j, centre = origin + spacing * (i, j). Regions
    /// whose centre is not free are marked invalid and disconnected.
    inline Roadmap MakeLattice(const int nx, const int ny, const double spacing, const Point2 origin,
                               const World* world = nullptr)
    {
        Roadmap rm;
        rm.min_clearance = 0.5 * spacing;
        for(int j = 0; j < ny; ++j)
            for(int i = 0; i < nx; ++i)
            {
                RoadmapRegion r;
                r.center = {origin[0] + spacing * i, origin[1] + spacing * j};
                r.valid  = world == nullptr || world->Free(r.center, 0.5);
                rm.regions.push_back(r);
            }
        auto link = [&](const int a, const int b)
        {
            auto& ra = rm.regions[static_cast<std::size_t>(a)];
            auto& rb = rm.regions[static_cast<std::size_t>(b)];
            if(!ra.valid || !rb.valid)
                return;
            ra.neighbors.push_back(b);
            ra.dists.push_back(spacing);
            ra.weights.push_back(spacing);
            rb.neighbors.push_back(a);
            rb.dists.push_back(spacing);
            rb.weights.push_back(spacing);
        };
        for(int j = 0; j < ny; ++j)
            for(int i = 0; i < nx; ++i)
            {
                const int id = i + nx * j;
                if(i + 1 < nx)
                    link(id, id + 1);
                if(j + 1 < ny)
                    link(id, id + nx);
            }
        // Point location: nearest lattice node (clamped).
        rm.locate = [nx, ny, spacing, origin](const Point2& p)
        {
            const int i = std::clamp(static_cast<int>(std::lround((p[0] - origin[0]) / spacing)), 0, nx - 1);
            const int j = std::clamp(static_cast<int>(std::lround((p[1] - origin[1]) / spacing)), 0, ny - 1);
            return i + nx * j;
        };
        // Sampling inside a region: a disc around its centre. Capture the
        // centres by value so the callable stays valid when the Roadmap is copied.
        std::vector<Point2> centers;
        for(const auto& r : rm.regions)
            centers.push_back(r.center);
        rm.sample_in_region = [centers, spacing](const int rid, double, Rng& rng)
        {
            const auto& c = centers[static_cast<std::size_t>(rid)];
            return SamplePointInCircle(rng, c[0], c[1], 0.3 * spacing);
        };
        return rm;
    }
}
