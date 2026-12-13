#pragma once
// Bullet raycast vehicle: the physics-based vehicle of [IROS14] and [JAIR18]
// (docs/papers/README.md). Optional target,
// built only with --//:with_bullet=true. State is serialised into a flat
// vector so it can be stored by value in trees (docs/DECISIONS.md):
//   [ 0.. 2] chassis origin, [ 3.. 6] chassis rotation quaternion,
//   [ 7.. 9] linear velocity, [10..12] angular velocity,
//   then per wheel (4x): steering, rotation, delta rotation, suspension length,
//   wheels-suspension force, skid info.

#include "le_planners/algo/integration.hpp"
#include "le_planners/algo/pid.hpp"
#include "le_planners/proto/robots.pb.h"
#include "le_planners/robots/vehicle.hpp"

#include <memory>

class btDefaultCollisionConfiguration;
class btCollisionDispatcher;
class btBroadphaseInterface;
class btSequentialImpulseConstraintSolver;
class btDiscreteDynamicsWorld;
class btRigidBody;
class btCollisionShape;
class btTriangleIndexVertexArray;
class btRaycastVehicle;
class btVehicleRaycaster;

namespace le_planners
{
    class BulletCarVehicle : public Vehicle
    {
    public:
        BulletCarVehicle(const Scene& scene, const google::protobuf::Message& options);
        ~BulletCarVehicle() override;
        BulletCarVehicle(const BulletCarVehicle&)            = delete;
        BulletCarVehicle& operator=(const BulletCarVehicle&) = delete;

        [[nodiscard]] State  GetState() const override;
        void                 SetState(const State& s) override;
        void                 SetStateFromCfg(const Cfg& c) override;
        [[nodiscard]] Cfg    GetCfg() const override;
        [[nodiscard]] double GetSpeed() const override;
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
        [[nodiscard]] std::string TypeName() const override { return "bullet_car"; }

    private:
        struct World;  // owns every Bullet object (RAII)

        void   Steer(const Point2& target, double desired_forward, double desired_reverse, double stop_radius,
                     bool stopping, Rng& rng);
        void   ApplyControl(double engine, double brake, double steering);
        [[nodiscard]] double Yaw() const;

        const Scene*           scene_;
        std::unique_ptr<World> world_;
        double                 max_engine_force_;
        double                 max_steering_;
        double                 max_steering_step_;
        double                 max_vel_;
        double                 dt_ = 0.05;
        double                 body_length_ = 4.0, body_width_ = 1.5, body_height_ = 1.0;
        Polygon                footprint_;
        algo::Pid              pid_steer_, pid_vel_, pid_loc_;
        double                 u_[3]{0, 0, 0};
    };
}
