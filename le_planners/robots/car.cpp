#include "le_planners/robots/car.hpp"

#include <chrono>
#include <cmath>
#include <numbers>
#include <tuple>
#include <utility>

namespace le_planners
{
    namespace
    {
        constexpr double kPi = std::numbers::pi;
    }

    config::CarOptions CarParams::DefaultOptions()
    {
        config::CarOptions o;
        o.set_body_length(4.0);
        o.set_body_width(1.5);
        o.set_max_steer_deg(60);
        o.set_max_velocity(8);
        o.set_max_acceleration(2);
        o.set_max_steer_velocity(4);
        o.set_time_step(0.05);
        return o;
    }

    CarParams CarParams::FromOptions(const config::CarOptions& o)
    {
        CarParams p;
        p.body_length   = o.body_length();
        p.body_width    = o.body_width();
        p.max_steer     = o.max_steer_deg() * kPi / 180;
        p.min_steer     = -p.max_steer;
        p.max_vel       = o.max_velocity();
        p.min_vel       = -p.max_vel;
        p.max_acc       = o.max_acceleration();
        p.min_acc       = -p.max_acc;
        p.max_steer_vel = o.max_steer_velocity();
        p.min_steer_vel = -p.max_steer_vel;
        p.dt            = o.time_step();
        return p;
    }

    CarVehicle::CarVehicle(const Scene& scene, const google::protobuf::Message& options)
        : CarVehicle(scene, CarParams::FromOptions(ResolveOptions(options, CarParams::DefaultOptions())))
    {
    }

    CarVehicle::CarVehicle(const Scene& scene, CarParams p) : scene_(&scene), params_(p)
    {
        const double hl = 0.5 * params_.body_length;
        const double hw = 0.5 * params_.body_width + params_.wheel_thick;
        collision_box_  = Polygon::FromBox(-hl, -hw, hl, hw);
    }

    void CarVehicle::SetStateFromCfg(const Cfg& c)
    {
        s_.assign(kDim, 0.0);
        s_[kX]     = c[0];
        s_[kY]     = c[1];
        s_[kTheta] = c[2];
    }

    void CarVehicle::StartSteerToPosition(Rng&)
    {
        pid_steer_.Reset();
        pid_steer_.desired = 0;
        pid_vel_.Reset();
    }

    void CarVehicle::StartSteerToStop(Rng&)
    {
        pid_vel_.Reset();
        pid_vel_.desired = 0;
        pid_steer_.Reset();
        pid_steer_.desired = 0;
    }

    void CarVehicle::Steer(const Point2& target, const double desired_forward, const double desired_reverse, Rng& rng)
    {
        const Point2 u{target[0] - s_[kX], target[1] - s_[kY]};
        const double dist = std::hypot(u[0], u[1]);
        const double th   = s_[kTheta];
        const double psi  = s_[kSteer];
        const Point2 v{std::cos(th + psi), std::sin(th + psi)};
        const Point2 c{std::cos(th - psi), std::sin(th - psi)};
        const Point2 r{std::cos(th), std::sin(th)};
        const double angle = algo::AngleNormalize(algo::VecFromToAngleCCW(r, u), 0);

        if(angle > 0.75 * kPi && angle < 1.25 * kPi && algo::PointDistance({s_[kX], s_[kY]}, target) < 15 &&
           s_[kVel] < params_.max_vel / 3)
        {
            pid_vel_.desired = algo::UniformReal(rng, 0.5, 1.0) * desired_reverse;
            if(dist > params_.body_length / 2)
                u_[1] = pid_steer_.Update(algo::VecFromToAngleCCW(u, c), params_.dt);
        }
        else
        {
            pid_vel_.desired = algo::UniformReal(rng, 0.5, 1.0) * desired_forward;
            if(dist > params_.body_length / 2)
                u_[1] = pid_steer_.Update(algo::VecFromToAngleCCW(u, v), params_.dt);
        }
        u_[0] = pid_vel_.Update(s_[kVel], params_.dt);
        ClampControls();
    }

    void CarVehicle::SteerToPosition(const Point2& t, Rng& rng)
    {
        Steer(t, params_.max_vel, params_.min_vel, rng);
    }

    void CarVehicle::SteerToStop(const Point2& t, Rng& rng)
    {
        const double dist = std::hypot(t[0] - s_[kX], t[1] - s_[kY]);
        pid_loc_.kp       = 0.01 * params_.max_vel;
        pid_loc_.ki       = 0.01 * params_.max_vel;
        pid_loc_.kd       = 0.005 * params_.max_vel;
        pid_loc_.Reset();
        pid_loc_.desired = 1;
        double desired   = -pid_loc_.Update(dist, params_.dt);
        desired          = std::clamp(desired, params_.min_vel, params_.max_vel);
        if(dist < 2.5)
            desired = 0;
        Steer(t, desired, -desired, rng);
    }

    void CarVehicle::ClampControls()
    {
        u_[0] = std::clamp(u_[0], params_.min_acc, params_.max_acc);
        u_[1] = std::clamp(u_[1], params_.min_steer_vel, params_.max_steer_vel);
    }

    void CarVehicle::SampleControl(Rng& rng)
    {
        u_[0] = algo::UniformReal(rng, params_.min_acc, params_.max_acc);
        u_[1] = algo::UniformReal(rng, params_.min_steer_vel, params_.max_steer_vel);
    }

    void CarVehicle::ClampState(std::span<double> s) const
    {
        s[kVel]         = std::clamp(s[kVel], params_.min_vel, params_.max_vel);
        const double sa = algo::AngleNormalize(s[kSteer], -kPi);
        if(sa < params_.min_steer)
            s[kSteer] = params_.min_steer;
        else if(sa > params_.max_steer)
            s[kSteer] = params_.max_steer;
    }

    void CarVehicle::SimulateOneStep(Rng& rng)
    {
        algo::ScopedTimer timer(metrics, "SimulateTime");
        double dt = std::fabs(algo::TimeStepConstantAcceleration(
            s_[kVel], u_[0], algo::UniformReal(rng, params_.min_dist_step, params_.max_dist_step)));
        dt = std::min(dt, params_.dt);

        const double wheelbase = params_.body_length - 2 * params_.wheel_radius;
        const double acc       = u_[0];
        const double steer_vel = u_[1];
        State        snew(kDim);
        algo::Rk4Step(s_, dt,
                      [&](std::span<const double> s, double, std::span<double> ds)
                      {
                          const double psi = s[kSteer];
                          const double cp  = std::cos(psi);
                          ds[kX]           = s[kVel] * std::cos(s[kTheta]) * cp;
                          ds[kY]           = s[kVel] * std::sin(s[kTheta]) * cp;
                          ds[kTheta]       = s[kVel] * std::sin(psi) / wheelbase;
                          ds[kVel]         = acc;
                          ds[kSteer]       = steer_vel;
                      },
                      std::span<double>(snew));
        ClampState(snew);
        s_ = std::move(snew);
    }

    bool CarVehicle::IsStateValid()
    {
        return !scene_->Collides(collision_box_.Transformed(GetCfg()));
    }

    Cfg CarVehicle::SampleCfg(Rng& rng) const
    {
        const auto mn = scene_->Min();
        const auto mx = scene_->Max();
        const double x = algo::UniformReal(rng, mn[0], mx[0]);
        const double y = algo::UniformReal(rng, mn[1], mx[1]);
        return {x, y, algo::UniformReal(rng, -kPi, kPi)};
    }

    double CarVehicle::DistanceCfg(const Cfg& a, const Cfg& b) const
    {
        // Euclidean over (x, y, theta), without angle wrapping.
        return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
    }

    std::vector<Polygon> CarVehicle::Footprint(const Cfg& c) const { return {collision_box_.Transformed(c)}; }

    std::vector<VisualPart> CarVehicle::VisualParts(const State& s) const
    {
        // The car of the ICAPS'17 / JAIR'18 figures: a body 1 high resting on
        // the wheels, the wheels just outside the body at its corners.
        constexpr double kBodyHeight = 1.0;
        const auto&      p           = params_;
        const double     c = std::cos(s[kTheta]), sn = std::sin(s[kTheta]);
        const auto       at = [&](const double lx, const double ly) {
            return std::pair{s[kX] + c * lx - sn * ly, s[kY] + sn * lx + c * ly};
        };
        std::vector<VisualPart> parts;
        parts.push_back({.name   = "body",
                         .shape  = VisualPart::Shape::kBox,
                         .x      = s[kX],
                         .y      = s[kY],
                         .z      = p.wheel_radius + 0.5 * kBodyHeight,
                         .yaw    = s[kTheta],
                         .length = p.body_length,
                         .width  = p.body_width,
                         .height = kBodyHeight});
        const double wx = 0.5 * p.body_length - p.wheel_radius;
        const double wy = 0.5 * p.body_width + 0.5 * p.wheel_thick;
        const double steer = s.size() > kSteer ? s[kSteer] : 0.0;
        for(const auto& [name, lx, ly, turn] : {std::tuple{"wheel_back_left", -wx, wy, 0.0},
                                                std::tuple{"wheel_back_right", -wx, -wy, 0.0},
                                                std::tuple{"wheel_front_left", wx, wy, steer},
                                                std::tuple{"wheel_front_right", wx, -wy, steer}})
        {
            const auto [x, y] = at(lx, ly);
            parts.push_back({.name   = name,
                             .shape  = VisualPart::Shape::kWheel,
                             .x      = x,
                             .y      = y,
                             .z      = p.wheel_radius,
                             .yaw    = s[kTheta] + turn,
                             .length = 2 * p.wheel_radius,
                             .width  = p.wheel_thick,
                             .height = 2 * p.wheel_radius});
        }
        return parts;
    }

    double CarVehicle::ClearanceAt(const Cfg& c) const { return scene_->Distance(collision_box_.Transformed(c)); }
}

LE_REGISTER_VEHICLE(le_planners::CarVehicle, le_planners::config::CarOptions, "car", "2nd-order car with PID steering")
