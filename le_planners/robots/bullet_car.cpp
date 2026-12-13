#include "le_planners/robots/bullet_car.hpp"

#include <btBulletDynamicsCommon.h>
#include <BulletDynamics/Vehicle/btRaycastVehicle.h>

#include <cmath>
#include <numbers>
#include <vector>

namespace le_planners
{
    namespace
    {
        constexpr double kPi           = std::numbers::pi;
        constexpr int    kChassisDim   = 13;
        constexpr int    kPerWheel     = 8;
        constexpr int    kNumWheels    = 4;
        constexpr double kObstacleTop  = 2.0;  // ground height (0) + 2
        constexpr double kChassisMass  = 200;
    }

    /// Every Bullet object, released in reverse creation order.
    struct BulletCarVehicle::World
    {
        btDefaultCollisionConfiguration                  config;
        btCollisionDispatcher                            dispatcher{&config};
        btAxisSweep3                                     broadphase{btVector3(-1000, -1000, -1000), btVector3(1000, 1000, 1000)};
        btSequentialImpulseConstraintSolver              solver;
        btDiscreteDynamicsWorld                          world{&dispatcher, &broadphase, &solver, &config};
        std::vector<std::unique_ptr<btTriangleMesh>>     meshes;
        std::vector<std::unique_ptr<btCollisionShape>>   shapes;
        std::vector<std::unique_ptr<btRigidBody>>        bodies;
        std::unique_ptr<btDefaultVehicleRaycaster>       raycaster;
        btRaycastVehicle::btVehicleTuning                tuning;
        std::unique_ptr<btRaycastVehicle>                vehicle;
        btRigidBody*                                     chassis = nullptr;

        ~World()
        {
            if(vehicle)
                world.removeVehicle(vehicle.get());
            for(auto& b : bodies)
                world.removeRigidBody(b.get());
        }

        btRigidBody* AddBody(const float mass, const btTransform& tr, btCollisionShape* shape)
        {
            btVector3 inertia(0, 0, 0);
            if(mass != 0.f)
                shape->calculateLocalInertia(mass, inertia);
            auto body = std::make_unique<btRigidBody>(mass, nullptr, shape, inertia);
            body->setWorldTransform(tr);
            world.addRigidBody(body.get());
            bodies.push_back(std::move(body));
            return bodies.back().get();
        }
    };

    BulletCarVehicle::BulletCarVehicle(const Scene& scene, const google::protobuf::Message& options)
        : scene_(&scene), world_(std::make_unique<World>())
    {
        config::BulletCarOptions defaults;
        defaults.set_max_engine_force(2500);
        defaults.set_max_steering_step(0.2);
        defaults.set_max_velocity(8);
        const auto o       = ResolveOptions(options, defaults);
        max_engine_force_  = o.max_engine_force();
        max_steering_step_ = o.max_steering_step();
        max_vel_           = o.max_velocity();
        max_steering_      = 60 * kPi / 180;
        body_height_       = 1.5 - 0.5;
        footprint_         = Polygon::FromBox(-0.5 * body_length_, -0.5 * body_width_, 0.5 * body_length_, 0.5 * body_width_);

        auto& w = *world_;
        w.world.setGravity(btVector3(0, 0, -9.81));

        // Static environment: extruded obstacle polygons and walls, and a ground box.
        auto mesh = std::make_unique<btTriangleMesh>();
        auto add_prism = [&](const Polygon& p)
        {
            const auto& v = p.Vertices();
            for(std::size_t i = 0, n = v.size(); i < n; ++i)
            {
                const auto& a = v[i];
                const auto& b = v[(i + 1) % n];
                mesh->addTriangle(btVector3(a[0], a[1], 0), btVector3(b[0], b[1], 0), btVector3(b[0], b[1], kObstacleTop));
                mesh->addTriangle(btVector3(a[0], a[1], 0), btVector3(b[0], b[1], kObstacleTop), btVector3(a[0], a[1], kObstacleTop));
            }
            for(const auto& t : p.Triangulate())
                mesh->addTriangle(btVector3(v[t[0]][0], v[t[0]][1], kObstacleTop), btVector3(v[t[1]][0], v[t[1]][1], kObstacleTop),
                                  btVector3(v[t[2]][0], v[t[2]][1], kObstacleTop));
        };
        for(const auto& p : scene.obstacles)
            add_prism(p);
        for(const auto& p : scene.walls)
            add_prism(p);
        btTransform identity;
        identity.setIdentity();
        if(mesh->getNumTriangles() > 0)
        {
            w.shapes.push_back(std::make_unique<btBvhTriangleMeshShape>(mesh.get(), true));
            w.meshes.push_back(std::move(mesh));
            w.AddBody(0, identity, w.shapes.back().get());
        }
        const auto mn = scene.Min();
        const auto mx = scene.Max();
        w.shapes.push_back(std::make_unique<btBoxShape>(btVector3(0.5 * (mx[0] - mn[0]) + 10, 0.5 * (mx[1] - mn[1]) + 10, 0.25)));
        btTransform ground;
        ground.setIdentity();
        ground.setOrigin(btVector3(0.5 * (mn[0] + mx[0]), 0.5 * (mn[1] + mx[1]), -0.25));
        w.AddBody(0, ground, w.shapes.back().get());

        // Chassis (compound: box lifted by 1).
        w.shapes.push_back(std::make_unique<btBoxShape>(btVector3(0.5 * body_length_, 0.5 * body_width_, 0.5 * body_height_)));
        btCollisionShape* box      = w.shapes.back().get();
        auto              compound = std::make_unique<btCompoundShape>();
        btTransform       local;
        local.setIdentity();
        local.setOrigin(btVector3(0, 0, 1));
        compound->addChildShape(local, box);
        w.shapes.push_back(std::move(compound));
        w.chassis = w.AddBody(static_cast<float>(kChassisMass), identity, w.shapes.back().get());
        w.chassis->setActivationState(DISABLE_DEACTIVATION);

        w.raycaster = std::make_unique<btDefaultVehicleRaycaster>(&w.world);
        w.vehicle   = std::make_unique<btRaycastVehicle>(w.tuning, w.chassis, w.raycaster.get());
        w.world.addVehicle(w.vehicle.get());
        w.vehicle->setCoordinateSystem(0, 1, 2);  // right, up, forward axes

        const float  wheel_radius = 0.5f, wheel_width = 0.2f;
        const float  connection   = static_cast<float>(0.5 * body_height_ - 0.25);
        const btVector3 dir(0, 0, -1), axle(0, -1, 0);
        const btScalar  rest(0.6);
        const double hl = 0.5 * body_length_ - wheel_radius;
        const double hw = 0.5 * body_width_ + 0.5 * wheel_width;
        w.vehicle->addWheel(btVector3(hl, hw, connection), dir, axle, rest, wheel_radius, w.tuning, true);
        w.vehicle->addWheel(btVector3(hl, -hw, connection), dir, axle, rest, wheel_radius, w.tuning, true);
        w.vehicle->addWheel(btVector3(-hl, -hw, connection), dir, axle, rest, wheel_radius, w.tuning, false);
        w.vehicle->addWheel(btVector3(-hl, hw, connection), dir, axle, rest, wheel_radius, w.tuning, false);
        for(int i = 0; i < w.vehicle->getNumWheels(); ++i)
        {
            btWheelInfo& wheel                = w.vehicle->getWheelInfo(i);
            wheel.m_suspensionStiffness       = 20.f;
            wheel.m_wheelsDampingRelaxation   = 2.3f;
            wheel.m_wheelsDampingCompression  = 4.4f;
            wheel.m_frictionSlip              = 100000;
            wheel.m_rollInfluence             = 0.1f;
        }
    }

    BulletCarVehicle::~BulletCarVehicle() = default;

    State BulletCarVehicle::GetState() const
    {
        const auto&       w  = *world_;
        const btTransform tr = w.chassis->getWorldTransform();
        const btQuaternion q = tr.getRotation();
        const btVector3   lv = w.chassis->getLinearVelocity();
        const btVector3   av = w.chassis->getAngularVelocity();
        State s;
        for(const btScalar x : {tr.getOrigin()[0], tr.getOrigin()[1], tr.getOrigin()[2], q.x(), q.y(), q.z(), q.w(), lv[0],
                                lv[1], lv[2], av[0], av[1], av[2]})
            s.push_back(static_cast<double>(x));
        for(int i = 0; i < kNumWheels; ++i)
        {
            const btWheelInfo& wi = w.vehicle->getWheelInfo(i);
            for(const btScalar x : {wi.m_steering, wi.m_rotation, wi.m_deltaRotation, wi.m_raycastInfo.m_suspensionLength,
                                    wi.m_wheelsSuspensionForce, wi.m_skidInfo, wi.m_engineForce, wi.m_brake})
                s.push_back(static_cast<double>(x));
        }
        return s;
    }

    void BulletCarVehicle::SetState(const State& s)
    {
        auto& w = *world_;
        w.chassis->clearForces();
        w.world.getBroadphase()->getOverlappingPairCache()->cleanProxyFromPairs(w.chassis->getBroadphaseHandle(),
                                                                                w.world.getDispatcher());
        for(int i = 0; i < kNumWheels; ++i)
        {
            btWheelInfo& wi                    = w.vehicle->getWheelInfo(i);
            const auto   k                     = static_cast<std::size_t>(kChassisDim + i * kPerWheel);
            wi.m_rotation                      = static_cast<btScalar>(s[k + 1]);
            wi.m_deltaRotation                 = static_cast<btScalar>(s[k + 2]);
            wi.m_raycastInfo.m_suspensionLength = static_cast<btScalar>(s[k + 3]);
            wi.m_wheelsSuspensionForce         = static_cast<btScalar>(s[k + 4]);
            wi.m_skidInfo                      = static_cast<btScalar>(s[k + 5]);
            wi.m_engineForce                   = static_cast<btScalar>(s[k + 6]);
            wi.m_brake                         = static_cast<btScalar>(s[k + 7]);
        }
        btTransform tr;
        tr.setOrigin(btVector3(s[0], s[1], s[2]));
        tr.setRotation(btQuaternion(s[3], s[4], s[5], s[6]));
        w.chassis->setWorldTransform(tr);
        w.chassis->setLinearVelocity(btVector3(s[7], s[8], s[9]));
        w.chassis->setAngularVelocity(btVector3(s[10], s[11], s[12]));
        for(int i = 0; i < kNumWheels; ++i)
            w.vehicle->setSteeringValue(static_cast<btScalar>(s[static_cast<std::size_t>(kChassisDim + i * kPerWheel)]), i);
        w.vehicle->resetSuspension();
        for(int i = 0; i < kNumWheels; ++i)
            w.vehicle->updateWheelTransform(i, false);
    }

    void BulletCarVehicle::SetStateFromCfg(const Cfg& c)
    {
        State s = GetState();
        btTransform tr;
        tr.setRotation(btQuaternion(btVector3(0, 0, 1), c[2]));
        s[0] = c[0];
        s[1] = c[1];
        s[2] = 0.5 * body_height_;  // ground height + body height / 2
        const btQuaternion q = tr.getRotation();
        s[3] = q.x();
        s[4] = q.y();
        s[5] = q.z();
        s[6] = q.w();
        SetState(s);
        // Let the suspension settle.
        Rng dummy(0);
        for(int i = 0; i < 100; ++i)
            SimulateOneStep(dummy);
    }

    double BulletCarVehicle::Yaw() const
    {
        btScalar yaw, pitch, roll;
        btMatrix3x3(world_->chassis->getWorldTransform().getBasis()).getEulerYPR(yaw, pitch, roll);
        return yaw;
    }

    Cfg BulletCarVehicle::GetCfg() const
    {
        const btVector3 o = world_->chassis->getWorldTransform().getOrigin();
        const btVector3 v = world_->chassis->getLinearVelocity();
        // Note: the heading of the *velocity*, not of the chassis (docs/STATUS.md).
        return {o[0], o[1], algo::AngleNormalize(std::atan2(v[1], v[0]), -kPi)};
    }

    double BulletCarVehicle::GetSpeed() const
    {
        const btVector3 v = world_->chassis->getLinearVelocity();
        return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    }

    void BulletCarVehicle::StartSteerToPosition(Rng&)
    {
        pid_steer_.Reset();
        pid_steer_.desired = 0;
        pid_vel_.Reset();
        pid_vel_.desired = max_vel_;
        pid_vel_.kp      = 0.05 * max_engine_force_;
        pid_vel_.ki = pid_vel_.kd = 0.1 * pid_vel_.kp;
    }

    void BulletCarVehicle::StartSteerToStop(Rng& rng)
    {
        StartSteerToPosition(rng);
        pid_vel_.desired = 0;
    }

    void BulletCarVehicle::Steer(const Point2& target, const double desired_forward, const double desired_reverse,
                                 const double, const bool, Rng& rng)
    {
        auto&           w     = *world_;
        const double    theta = Yaw();
        const double    prev  = w.vehicle->getSteeringValue(0);
        const btVector3 pos   = w.chassis->getWorldTransform().getOrigin();
        const btVector3 lv    = w.chassis->getLinearVelocity();
        const Point2    u{target[0] - pos[0], target[1] - pos[1]};
        const Point2    v{lv[0], lv[1]};
        const Point2    r{std::cos(theta), std::sin(theta)};
        const Point2    v1{std::cos(theta + prev), std::sin(theta + prev)};
        const Point2    v2{std::cos(theta - prev), std::sin(theta - prev)};
        const double    vnorm = v[0] * v[0] + v[1] * v[1];
        const double    angle = algo::AngleNormalize(algo::VecFromToAngleCCW(r, u), 0);
        double          steer = 0;
        double          force = 0;
        if(angle > 0.75 * kPi && angle < 1.25 * kPi && algo::PointDistance(algo::XY(GetCfg()), target) < 15)
        {
            pid_vel_.desired = algo::UniformReal(rng, 0.5, 1.0) * desired_reverse;
            force            = pid_vel_.Update(-GetSpeed(), dt_);
            steer            = vnorm > algo::kEpsilon ? pid_steer_.Update(algo::VecFromToAngleCCW(u, v2), dt_) : 0;
        }
        else
        {
            pid_vel_.desired = algo::UniformReal(rng, 0.5, 1.0) * desired_forward;
            force            = pid_vel_.Update(GetSpeed(), dt_);
            steer            = vnorm > algo::kEpsilon ? pid_steer_.Update(algo::VecFromToAngleCCW(u, v1), dt_) : 0;
        }
        // Note: clamps to the absolute step value, then ApplyControl adds it (docs/STATUS.md).
        if(steer - prev > max_steering_step_)
            steer = max_steering_step_;
        else if(prev - steer > max_steering_step_)
            steer = -max_steering_step_;
        force = std::clamp(force, -max_engine_force_, max_engine_force_);
        ApplyControl(force, 0, steer);
    }

    void BulletCarVehicle::SteerToPosition(const Point2& t, Rng& rng) { Steer(t, max_vel_, -max_vel_, 0, false, rng); }

    void BulletCarVehicle::SteerToStop(const Point2& t, Rng& rng)
    {
        const btVector3 pos  = world_->chassis->getWorldTransform().getOrigin();
        const double    dist = std::hypot(t[0] - pos[0], t[1] - pos[1]);
        pid_loc_.kp          = 0.01 * max_vel_;
        pid_loc_.ki          = 0.01 * max_vel_;
        pid_loc_.kd          = 0.005 * max_vel_;
        pid_loc_.Reset();
        pid_loc_.desired = 1;
        double desired   = std::clamp(-pid_loc_.Update(dist, dt_), -max_vel_, max_vel_);
        if(dist < 1)
            desired = 0;
        Steer(t, desired, -desired, 1, true, rng);
    }

    void BulletCarVehicle::ApplyControl(const double engine, const double brake, const double steering)
    {
        auto& v = *world_->vehicle;
        u_[0]   = engine;
        u_[1]   = brake;
        u_[2]   = steering;
        const double us = std::clamp(steering + v.getSteeringValue(0), -max_steering_, max_steering_);
        for(const int i : {2, 3})
        {
            v.applyEngineForce(static_cast<btScalar>(engine), i);
            v.setBrake(static_cast<btScalar>(brake), i);
        }
        v.setSteeringValue(static_cast<btScalar>(us), 0);
        v.setSteeringValue(static_cast<btScalar>(us), 1);
    }

    void BulletCarVehicle::SampleControl(Rng& rng)
    {
        const double f = algo::UniformReal(rng, 0.5 * max_engine_force_, max_engine_force_);
        const double s = algo::UniformReal(rng, -max_steering_, max_steering_);
        ApplyControl(f, 0, s);
    }

    void BulletCarVehicle::SimulateOneStep(Rng&)
    {
        algo::ScopedTimer timer(metrics, "SimulateTime");
        world_->world.stepSimulation(static_cast<btScalar>(dt_), 0, static_cast<btScalar>(dt_));
    }

    bool BulletCarVehicle::IsStateValid()
    {
        const btVector3 o  = world_->chassis->getWorldTransform().getOrigin();
        const auto      mn = scene_->Min();
        const auto      mx = scene_->Max();
        if(o[0] < mn[0] || o[1] < mn[1] || o[0] > mx[0] || o[1] > mx[1])
            return false;
        return !scene_->Collides(footprint_.Transformed({o[0], o[1], Yaw()}));
    }

    Cfg BulletCarVehicle::SampleCfg(Rng& rng) const
    {
        const auto   mn = scene_->Min();
        const auto   mx = scene_->Max();
        const double x  = algo::UniformReal(rng, mn[0], mx[0]);
        const double y  = algo::UniformReal(rng, mn[1], mx[1]);
        return {x, y, algo::UniformReal(rng, -kPi, kPi)};
    }

    double BulletCarVehicle::DistanceCfg(const Cfg& a, const Cfg& b) const
    {
        return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
    }

    std::vector<Polygon> BulletCarVehicle::Footprint(const Cfg& c) const { return {footprint_.Transformed(c)}; }
}

LE_REGISTER_VEHICLE(le_planners::BulletCarVehicle, le_planners::config::BulletCarOptions,
                    "bullet_car", "Bullet raycast vehicle")
