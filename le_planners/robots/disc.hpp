#pragma once
// A round robot that moves in any direction (holonomic): state (x, y, theta,
// vx, vy), control a velocity. Its heading turns to the way it moves; being
// round, it collides the same whatever the heading. It is the robot that a
// geometric planner (RRT* with straight lines) plans for: any straight
// segment free of obstacles is a motion it can make.

#include "le_planners/proto/robots.pb.h"
#include "le_planners/robots/vehicle.hpp"

#include <cmath>

namespace le_planners
{
    class DiscVehicle : public Vehicle
    {
    public:
        enum : std::size_t
        {
            kX = 0,
            kY,
            kTheta,
            kVx,
            kVy,
            kDim
        };

        DiscVehicle(const Scene& scene, const google::protobuf::Message& options);
        DiscVehicle(const Scene& scene, const config::DiscOptions& options);
        /// Throws ConfigError unless all three are positive.
        DiscVehicle(const Scene& scene, double radius, double max_velocity, double time_step);

        [[nodiscard]] State  GetState() const override { return s_; }
        void                 SetState(const State& s) override { s_ = s; }
        void                 SetStateFromCfg(const Cfg& c) override;
        [[nodiscard]] Cfg    GetCfg() const override { return {s_[kX], s_[kY], s_[kTheta]}; }
        [[nodiscard]] double GetSpeed() const override { return std::hypot(s_[kVx], s_[kVy]); }
        void                 StartSteerToPosition(Rng& rng) override;
        void                 StartSteerToStop(Rng& rng) override;
        void                 SteerToPosition(const Point2& t, Rng& rng) override;
        void                 SteerToStop(const Point2& t, Rng& rng) override;
        void                 SampleControl(Rng& rng) override;
        void                 SimulateOneStep(Rng& rng) override;
        [[nodiscard]] bool   IsStateValid() override;
        [[nodiscard]] Cfg    SampleCfg(Rng& rng) const override;
        /// The distance between the centres: the heading does not matter.
        [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const override;
        [[nodiscard]] std::vector<Polygon> Footprint(const Cfg& c) const override;
        [[nodiscard]] std::string TypeName() const override { return "disc"; }
        /// A low cylinder.
        [[nodiscard]] std::vector<VisualPart> VisualParts(const State& s) const override;

        [[nodiscard]] double Radius() const { return radius_; }

    private:
        /// Heads for `target` at `speed`, without passing it within one step.
        void Head(const Point2& target, double speed);

        const Scene* scene_;
        double       radius_, max_vel_, dt_;
        double       speed_ = 0;     // the speed StartSteerToPosition chose
        State        s_     = State(kDim, 0.0);
        Polygon      shape_;         // local frame
    };
}
