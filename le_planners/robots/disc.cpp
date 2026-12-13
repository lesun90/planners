#include "le_planners/robots/disc.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace le_planners
{
    namespace
    {
        constexpr double kPi        = std::numbers::pi;
        constexpr int    kSides     = 16;   // the polygon that stands for the circle
        constexpr double kBodyHeight = 0.8;  // display only

        config::DiscOptions Defaults()
        {
            config::DiscOptions o;
            o.set_radius(1.0);
            o.set_max_velocity(4);
            o.set_time_step(0.05);
            return o;
        }
    }

    DiscVehicle::DiscVehicle(const Scene& scene, const google::protobuf::Message& options)
        : DiscVehicle(scene, ResolveOptions(options, Defaults()))
    {
    }

    DiscVehicle::DiscVehicle(const Scene& scene, const config::DiscOptions& o)
        : DiscVehicle(scene, o.radius(), o.max_velocity(), o.time_step())
    {
    }

    DiscVehicle::DiscVehicle(const Scene& scene, const double radius, const double max_velocity, const double time_step)
        : scene_(&scene), radius_(radius), max_vel_(max_velocity), dt_(time_step)
    {
        if(!(radius_ > 0) || !(max_vel_ > 0) || !(dt_ > 0))
            throw ConfigError("disc: radius, max_velocity and time_step must be positive");
        // Circumscribed, so the polygon holds the whole disc.
        const double         r = radius_ / std::cos(kPi / kSides);
        std::vector<Point2>  pts;
        for(int i = 0; i < kSides; ++i)
            pts.push_back({r * std::cos(2 * kPi * i / kSides), r * std::sin(2 * kPi * i / kSides)});
        shape_ = Polygon(std::move(pts));
    }

    void DiscVehicle::SetStateFromCfg(const Cfg& c)
    {
        s_.assign(kDim, 0.0);
        s_[kX]     = c[0];
        s_[kY]     = c[1];
        s_[kTheta] = c[2];
    }

    void DiscVehicle::StartSteerToPosition(Rng& rng) { speed_ = algo::UniformReal(rng, 0.5, 1.0) * max_vel_; }

    void DiscVehicle::StartSteerToStop(Rng& rng) { StartSteerToPosition(rng); }

    void DiscVehicle::Head(const Point2& target, const double speed)
    {
        const double dx = target[0] - s_[kX], dy = target[1] - s_[kY];
        const double d  = std::hypot(dx, dy);
        const double v  = d > 0 ? std::min(speed, d / dt_) : 0.0;
        s_[kVx]         = d > 0 ? v * dx / d : 0.0;
        s_[kVy]         = d > 0 ? v * dy / d : 0.0;
    }

    void DiscVehicle::SteerToPosition(const Point2& t, Rng&) { Head(t, speed_); }

    void DiscVehicle::SteerToStop(const Point2& t, Rng&)
    {
        // Slows down over the last metres; stops there.
        const double d = std::hypot(t[0] - s_[kX], t[1] - s_[kY]);
        Head(t, std::min(speed_, d));
    }

    void DiscVehicle::SampleControl(Rng& rng)
    {
        const double a = algo::UniformReal(rng, -kPi, kPi);
        const double v = algo::UniformReal(rng, 0, max_vel_);
        s_[kVx]        = v * std::cos(a);
        s_[kVy]        = v * std::sin(a);
    }

    void DiscVehicle::SimulateOneStep(Rng&)
    {
        algo::ScopedTimer timer(metrics, "SimulateTime");
        s_[kX] += s_[kVx] * dt_;
        s_[kY] += s_[kVy] * dt_;
        if(s_[kVx] != 0 || s_[kVy] != 0)
            s_[kTheta] = std::atan2(s_[kVy], s_[kVx]);
    }

    bool DiscVehicle::IsStateValid() { return !scene_->Collides(shape_.Transformed(GetCfg())); }

    Cfg DiscVehicle::SampleCfg(Rng& rng) const
    {
        const auto   mn = scene_->Min();
        const auto   mx = scene_->Max();
        const double x  = algo::UniformReal(rng, mn[0], mx[0]);
        const double y  = algo::UniformReal(rng, mn[1], mx[1]);
        return {x, y, algo::UniformReal(rng, -kPi, kPi)};
    }

    double DiscVehicle::DistanceCfg(const Cfg& a, const Cfg& b) const { return std::hypot(a[0] - b[0], a[1] - b[1]); }

    std::vector<Polygon> DiscVehicle::Footprint(const Cfg& c) const { return {shape_.Transformed(c)}; }

    std::vector<VisualPart> DiscVehicle::VisualParts(const State& s) const
    {
        return {{.name   = "body",
                 .shape  = VisualPart::Shape::kCylinder,
                 .x      = s[kX],
                 .y      = s[kY],
                 .z      = 0.5 * kBodyHeight,
                 .yaw    = s[kTheta],
                 .length = 2 * radius_,
                 .width  = 2 * radius_,
                 .height = kBodyHeight}};
    }
}

LE_REGISTER_VEHICLE(le_planners::DiscVehicle, le_planners::config::DiscOptions, "disc",
                    "Round robot that moves in any direction (for geometric planners)")
