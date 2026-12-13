#include "le_planners/robots/snake.hpp"

#include <cmath>
#include <numbers>

namespace le_planners
{
    namespace
    {
        constexpr double kPi = std::numbers::pi;
        // Footprint of the car mesh for width 1: x in [-0.4664, 1.7904],
        // y in [-0.5, 0.5].
        constexpr double kCarMinX = -0.5597018059932132 / 1.2;
        constexpr double kCarMaxX = 2.1485327391352373 / 1.2;
    }

    config::SnakeOptions SnakeVehicle::DefaultOptions()
    {
        config::SnakeOptions o;
        o.set_num_links(5);
        o.set_body_length(1.75);
        o.set_body_width(1.0);
        o.set_attach_distance(0.01);
        o.set_max_steer_deg(85);
        o.set_max_velocity(2);
        o.set_max_acceleration(1);
        o.set_max_steer_velocity(2.7);
        o.set_time_step(0.1);
        o.set_front_wheel_driving(true);
        return o;
    }

    SnakeVehicle::SnakeVehicle(const Scene& scene, const google::protobuf::Message& options) : scene_(&scene)
    {
        const auto o   = ResolveOptions(options, DefaultOptions());
        links_         = o.num_links();
        length_        = o.body_length();
        width_         = o.body_width();
        attach_        = o.attach_distance();
        front_drive_   = o.front_wheel_driving();
        max_steer_     = o.max_steer_deg() * kPi / 180;
        max_vel_       = o.max_velocity();
        max_acc_       = o.max_acceleration();
        max_steer_vel_ = o.max_steer_velocity();
        dt_            = o.time_step();
        if(links_ == 0)
        {
            // car model scaled so that its width equals the robot width
            body_   = Polygon::FromBox(kCarMinX * width_, -0.5 * width_, kCarMaxX * width_, 0.5 * width_);
            length_ = kCarMaxX * width_;  // body length = bounding-box max x
        }
        else
            body_ = Polygon::FromBox(0, -0.5 * width_, length_, 0.5 * width_);
        s_.assign(kLinks + static_cast<std::size_t>(links_), 0.0);
    }

    void SnakeVehicle::SetState(const State& s) { s_ = s; }

    void SnakeVehicle::SetStateFromCfg(const Cfg& c)
    {
        s_.assign(s_.size(), 0.0);
        s_[kX]     = c[0];
        s_[kY]     = c[1];
        s_[kTheta] = c[2];
    }

    std::vector<Polygon> SnakeVehicle::Bodies(const State& s) const
    {
        std::vector<Polygon> out;
        out.push_back(body_.Transformed({s[kX], s[kY], s[kTheta]}));
        // Each link hangs behind the previous attachment point, rotated by its own angle.
        Point2 p{s[kX], s[kY]};
        for(int i = 0; i < links_; ++i)
        {
            const double a = s[kLinks + static_cast<std::size_t>(i)];
            // T = (p.x - (attach + L), p.y), rotated around p by a
            const double ox = -(attach_ + length_);
            const Cfg    tr{p[0] + std::cos(a) * ox, p[1] + std::sin(a) * ox, a};
            out.push_back(body_.Transformed(tr));
            p = {tr[0], tr[1]};
        }
        return out;
    }

    std::vector<Polygon> SnakeVehicle::Footprint(const Cfg& c) const
    {
        State s(s_.size(), 0.0);
        s[kX]     = c[0];
        s[kY]     = c[1];
        s[kTheta] = c[2];
        return Bodies(s);
    }

    std::vector<Polygon> SnakeVehicle::FootprintOfState(const State& s) const { return Bodies(s); }

    void SnakeVehicle::StartSteerToPosition(Rng& rng)
    {
        pid_steer_.Reset();
        pid_vel_.Reset();
        pid_steer_.desired = 0;
        pid_vel_.desired   = algo::UniformReal(rng, 0.75, 1.0) * max_vel_;
    }

    void SnakeVehicle::SteerToPosition(const Point2& t, Rng&)
    {
        const Point2 u{t[0] - s_[kX], t[1] - s_[kY]};
        const Point2 v{std::cos(s_[kTheta] + s_[kSteer]), std::sin(s_[kTheta] + s_[kSteer])};
        u_[1] = std::clamp(pid_steer_.Update(algo::VecFromToAngleCCW(u, v), dt_), -max_steer_vel_, max_steer_vel_);
        u_[0] = std::clamp(pid_vel_.Update(s_[kVel], dt_), -max_acc_, max_acc_);
    }

    void SnakeVehicle::SampleControl(Rng& rng)
    {
        u_[0] = algo::UniformReal(rng, -max_acc_, max_acc_);
        u_[1] = algo::UniformReal(rng, -max_steer_vel_, max_steer_vel_);
    }

    void SnakeVehicle::SimulateOneStep(Rng& rng)
    {
        algo::ScopedTimer timer(metrics, "SimulateTime");
        double dt = std::fabs(algo::TimeStepConstantAcceleration(
            s_[kVel], u_[0], algo::UniformReal(rng, min_dist_step_, max_dist_step_), 0.0));
        dt = std::min(dt, dt_);
        const double acc = u_[0], sv = u_[1];
        State        snew(s_.size());
        algo::Rk4Step(s_, dt,
                      [&](std::span<const double> s, double, std::span<double> ds)
                      {
                          const double steer = s[kSteer];
                          if(front_drive_)
                          {
                              const double cp = std::cos(steer);
                              ds[kX]          = s[kVel] * std::cos(s[kTheta]) * cp;
                              ds[kY]          = s[kVel] * std::sin(s[kTheta]) * cp;
                              ds[kTheta]      = s[kVel] * std::sin(steer) / length_;
                          }
                          else
                          {
                              ds[kX]     = s[kVel] * std::cos(s[kTheta]);
                              ds[kY]     = s[kVel] * std::sin(s[kTheta]);
                              ds[kTheta] = s[kVel] * std::tan(steer) / length_;
                          }
                          ds[kVel]     = acc;
                          ds[kSteer]   = sv;
                          double coeff = s[kVel] / (length_ + attach_);
                          double prev  = s[kTheta];
                          for(int i = 0; i < links_; ++i)
                          {
                              const std::size_t k = kLinks + static_cast<std::size_t>(i);
                              ds[k]               = coeff * std::sin(prev - s[k]);
                              coeff *= std::cos(prev - s[k]);
                              prev = s[k];
                          }
                      },
                      std::span<double>(snew));
        s_ = std::move(snew);  // the state is not clamped
    }

    bool SnakeVehicle::IsStateValid()
    {
        const auto mn = scene_->Min();
        const auto mx = scene_->Max();
        if(s_[kX] < mn[0] || s_[kX] > mx[0] || s_[kY] < mn[1] || s_[kY] > mx[1])
            return false;
        const auto bodies = Bodies(s_);
        for(const auto& b : bodies)
            for(const auto& o : scene_->obstacles)  // obstacles only (bounds via the grid test)
                if(geometry::PolygonsIntersect(b, o))
                    return false;
        // self collision between links at least 4 apart
        for(std::size_t i = 0; i < bodies.size(); ++i)
            for(std::size_t j = i + 4; j < bodies.size(); ++j)
                if(geometry::PolygonsIntersect(bodies[i], bodies[j]))
                    return false;
        return true;
    }

    Cfg SnakeVehicle::SampleCfg(Rng& rng) const
    {
        const auto   mn = scene_->Min();
        const auto   mx = scene_->Max();
        const double x  = algo::UniformReal(rng, mn[0], mx[0]);
        const double y  = algo::UniformReal(rng, mn[1], mx[1]);
        return {x, y, algo::UniformReal(rng, -kPi, kPi)};
    }
}

LE_REGISTER_VEHICLE(le_planners::SnakeVehicle, le_planners::config::SnakeOptions,
                    "snake", "Car with n trailer links; 0 links = car of the waypoint-following paper")
