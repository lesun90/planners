#pragma once
// Second-order car: state (x, y, theta, v, psi),
// controls (acceleration, steering velocity), RK4 integration, PID steering.

#include "le_planners/algo/integration.hpp"
#include "le_planners/algo/pid.hpp"
#include "le_planners/proto/robots.pb.h"
#include "le_planners/robots/vehicle.hpp"

#include <numbers>
#include <span>

namespace le_planners
{
    struct CarParams
    {
        double body_length   = 4.0;   // ROBOT_LENGTH
        double body_width    = 1.5;   // ROBOT_WIDTH
        double wheel_radius  = 0.5;
        double wheel_thick   = 0.2;
        double min_steer     = -60 * std::numbers::pi / 180;
        double max_steer     = 60 * std::numbers::pi / 180;
        double min_vel       = -8;
        double max_vel       = 8;
        double min_acc       = -2;
        double max_acc       = 2;
        double min_steer_vel = -4;
        double max_steer_vel = 4;
        double dt            = 0.05;  // SIMULATOR_TIME_STEP
        double min_dist_step = 0.5;
        double max_dist_step = 0.8;

        static CarParams FromOptions(const config::CarOptions& o);
        static config::CarOptions DefaultOptions();
    };

    class CarVehicle : public Vehicle
    {
    public:
        enum : std::size_t
        {
            kX = 0,
            kY,
            kTheta,
            kVel,
            kSteer,
            kDim
        };

        CarVehicle(const Scene& scene, const google::protobuf::Message& options);
        CarVehicle(const Scene& scene, CarParams p);

        [[nodiscard]] State  GetState() const override { return s_; }
        void                 SetState(const State& s) override { s_ = s; }
        void                 SetStateFromCfg(const Cfg& c) override;
        [[nodiscard]] Cfg    GetCfg() const override { return {s_[kX], s_[kY], s_[kTheta]}; }
        [[nodiscard]] double GetSpeed() const override { return std::fabs(s_[kVel]); }
        void                 StartSteerToPosition(Rng& rng) override;
        void                 StartSteerToStop(Rng& rng) override;
        void                 SteerToPosition(const Point2& t, Rng& rng) override;
        void                 SteerToStop(const Point2& t, Rng& rng) override;
        void                 SampleControl(Rng& rng) override;
        void                 SimulateOneStep(Rng& rng) override;
        [[nodiscard]] bool   IsStateValid() override;
        [[nodiscard]] Cfg    SampleCfg(Rng& rng) const override;
        [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const override;
        [[nodiscard]] std::vector<Polygon> Footprint(const Cfg& c) const override;
        [[nodiscard]] std::string TypeName() const override { return "car"; }
        /// Body box on four wheels; the front wheels turn with the steering angle.
        [[nodiscard]] std::vector<VisualPart> VisualParts(const State& s) const override;

        /// Clearance of the projected footprint at `c`.
        [[nodiscard]] double ClearanceAt(const Cfg& c) const;
        /// Valid when the clearance exceeds body_length / 4.
        [[nodiscard]] bool IsCfgValid(const Cfg& c) const { return ClearanceAt(c) > params_.body_length / 4; }
        [[nodiscard]] const CarParams& GetParams() const { return params_; }

    private:
        void   Steer(const Point2& target, double desired_forward, double desired_reverse, Rng& rng);
        void   ClampControls();
        void   ClampState(std::span<double> s) const;

        const Scene* scene_;
        CarParams    params_;
        State        s_ = State(kDim, 0.0);
        double       u_[2]{0, 0};
        Polygon      collision_box_;  // local frame
        algo::Pid    pid_steer_;
        algo::Pid    pid_vel_;
        algo::Pid    pid_loc_;
    };
}
