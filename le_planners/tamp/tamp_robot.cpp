#include "le_planners/tamp/tamp_robot.hpp"

#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace le_planners::tamp
{
    namespace
    {
        constexpr double kPi          = std::numbers::pi;
        constexpr double kDt          = 0.1;
        constexpr double kMinDistStep = 0.3;
        constexpr double kMaxDistStep = 0.7;
    }

    // ======================================================================
    // Robot
    // ======================================================================
    TampRobot::TampRobot() : max_steer_(70 * kPi / 180)
    {
        const double hw = 0.5 * body_width_ + wheel_height_;
        with_attachment_ = Polygon::FromBox(-wheel_radius_, -hw, body_length_ + attach_length_ + 2 * attach_radius_, hw);
        no_attachment_   = Polygon::FromBox(-wheel_radius_, -hw, body_length_, hw);
    }

    Point2 TampRobot::PickupPoint(std::span<const double> s) const
    {
        const double d = body_length_ + attach_length_ + attach_radius_;
        return {s[0] + std::cos(s[2]) * d, s[1] + std::sin(s[2]) * d};
    }

    bool TampRobot::CanBePickedUp(std::span<const double> s, const Point2& p) const
    {
        return algo::PointDistanceSquared(p, PickupPoint(s)) <= attach_radius_ * attach_radius_;
    }

    double TampRobot::PickupHeight() const { return wheel_radius_ + 0.5 * body_height_ - attach_height_; }

    void TampRobot::StartSteerToPosition(algo::Rng& rng)
    {
        pid_steer_.Reset();
        pid_vel_.Reset();
        pid_steer_.desired = 0;
        pid_vel_.desired   = algo::UniformReal(rng, 0.75, 1.0) * max_vel_;
    }

    void TampRobot::SteerToPosition(std::span<const double> s, const Point2& target, double u[2])
    {
        const Point2 p = PickupPoint(s);
        const Point2 d{target[0] - p[0], target[1] - p[1]};
        const Point2 v{std::cos(s[2] + s[4]), std::sin(s[2] + s[4])};
        u[1] = std::clamp(pid_steer_.Update(algo::VecFromToAngleCCW(d, v), kDt), -max_steer_vel_, max_steer_vel_);
        u[0] = std::clamp(pid_vel_.Update(s[3], kDt), -max_acc_, max_acc_);
    }

    void TampRobot::SampleControl(double u[2], algo::Rng& rng) const
    {
        u[0] = algo::UniformReal(rng, -max_acc_, max_acc_);
        u[1] = algo::UniformReal(rng, -max_steer_vel_, max_steer_vel_);
    }

    void TampRobot::SimulateOneStep(std::span<const double> s, const double u[2], std::span<double> snew,
                                    algo::Rng& rng) const
    {
        const double d  = algo::UniformReal(rng, kMinDistStep, kMaxDistStep);
        double       dt = std::fabs(algo::TimeStepConstantAcceleration(s[3], u[0], d));
        dt              = std::min(dt, kDt);
        const double acc = u[0], sv = u[1], L = body_length_;
        algo::Rk4Step(s.first(kDim), dt,
                      [&](std::span<const double> x, double, std::span<double> dx)
                      {
                          const double cp = std::cos(x[4]);
                          dx[0]           = x[3] * std::cos(x[2]) * cp;
                          dx[1]           = x[3] * std::sin(x[2]) * cp;
                          dx[2]           = x[3] * std::sin(x[4]) / L;
                          dx[3]           = acc;
                          dx[4]           = sv;
                      },
                      snew.first(kDim));
        snew[3]         = std::clamp(snew[3], -max_vel_, max_vel_);
        const double sa = algo::AngleNormalize(snew[4], -kPi);
        if(sa < -max_steer_)
            snew[4] = -max_steer_;
        else if(sa > max_steer_)
            snew[4] = max_steer_;
    }
}
