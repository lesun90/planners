#pragma once
// Car with a front pick-up attachment.

#include "le_planners/algo/integration.hpp"
#include "le_planners/algo/pid.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/geometry/polygon.hpp"

#include <span>

namespace le_planners::tamp
{
    using algo::Point2;
    using geometry::Polygon;

    /// Car with a front pick-up attachment. Stateless
    /// dynamics on an explicit state (x, y, theta, v, psi); PID state inside.
    class TampRobot
    {
    public:
        static constexpr std::size_t kDim = 5;
        TampRobot();
        [[nodiscard]] Point2 PickupPoint(std::span<const double> s) const;
        [[nodiscard]] bool   CanBePickedUp(std::span<const double> s, const Point2& p) const;
        [[nodiscard]] double PickupHeight() const;
        void StartSteerToPosition(algo::Rng& rng);
        void SteerToPosition(std::span<const double> s, const Point2& target, double u[2]);
        void SampleControl(double u[2], algo::Rng& rng) const;
        void SimulateOneStep(std::span<const double> s, const double u[2], std::span<double> snew, algo::Rng& rng) const;
        [[nodiscard]] Polygon BoxWithAttachment() const { return with_attachment_; }
        [[nodiscard]] Polygon BoxNoAttachment() const { return no_attachment_; }

    private:
        double body_length_ = 2.7, body_width_ = 2.7, body_height_ = 2.5;
        double wheel_radius_ = 1.0, wheel_height_ = 0.4;
        double attach_length_ = 2.7, attach_height_ = 0.3, attach_radius_ = 1.8;
        double max_steer_, max_vel_ = 8, max_acc_ = 2, max_steer_vel_ = 2;
        Polygon with_attachment_, no_attachment_;
        algo::Pid pid_steer_, pid_vel_;
    };
}
