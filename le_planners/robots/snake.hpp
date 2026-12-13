#pragma once
// Car pulling n trailer links: the high-dimensional snake robot of [IROS14]
// (docs/papers/README.md). With 0 links it is the car of the waypoint-following
// planner (footprint of a car mesh, scaled to the configured width).

#include "le_planners/algo/integration.hpp"
#include "le_planners/algo/pid.hpp"
#include "le_planners/proto/robots.pb.h"
#include "le_planners/robots/vehicle.hpp"

#include <span>

namespace le_planners
{
    class SnakeVehicle : public Vehicle
    {
    public:
        enum : std::size_t
        {
            kX = 0,
            kY,
            kTheta,
            kVel,
            kSteer,
            kLinks
        };

        SnakeVehicle(const Scene& scene, const google::protobuf::Message& options);
        static config::SnakeOptions DefaultOptions();

        [[nodiscard]] State  GetState() const override { return s_; }
        void                 SetState(const State& s) override;
        void                 SetStateFromCfg(const Cfg& c) override;
        [[nodiscard]] Cfg    GetCfg() const override { return {s_[kX], s_[kY], s_[kTheta]}; }
        [[nodiscard]] double GetSpeed() const override { return std::fabs(s_[kVel]); }
        void                 StartSteerToPosition(Rng& rng) override;
        void                 StartSteerToStop(Rng& rng) override { StartSteerToPosition(rng); }
        void                 SteerToPosition(const Point2& t, Rng& rng) override;
        void                 SteerToStop(const Point2& t, Rng& rng) override { SteerToPosition(t, rng); }
        void                 SampleControl(Rng& rng) override;
        void                 SimulateOneStep(Rng& rng) override;
        [[nodiscard]] bool   IsStateValid() override;
        [[nodiscard]] Cfg    SampleCfg(Rng& rng) const override;
        [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const override
        {
            return std::hypot(a[0] - b[0], a[1] - b[1]);  // planar distance
        }
        [[nodiscard]] std::vector<Polygon> Footprint(const Cfg& c) const override;
        [[nodiscard]] std::vector<Polygon> FootprintOfState(const State& s) const override;
        [[nodiscard]] std::string TypeName() const override { return "snake"; }

        [[nodiscard]] double MinDistOneStep() const { return min_dist_step_; }

    private:
        [[nodiscard]] std::vector<Polygon> Bodies(const State& s) const;

        const Scene* scene_;
        int          links_;
        double       length_;
        double       width_;
        double       attach_;
        bool         front_drive_;
        double       max_steer_, max_vel_, max_acc_, max_steer_vel_;
        double       dt_;
        double       min_dist_step_ = 0.5;
        double       max_dist_step_ = 0.8;
        Polygon      body_;  // local frame
        State        s_;
        double       u_[2]{0, 0};
        algo::Pid    pid_steer_;
        algo::Pid    pid_vel_;
    };
}
