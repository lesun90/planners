#pragma once
// Runtime-polymorphic vehicle used by the framework. It satisfies the
// algo::Vehicle concept, so every algorithm template works with it directly.

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/types.hpp"
#include "le_planners/algo/vehicle.hpp"
#include "le_planners/core/config.hpp"
#include "le_planners/core/registry.hpp"
#include "le_planners/geometry/polygon.hpp"
#include "le_planners/scene/scene.hpp"

#include <memory>
#include <string>
#include <vector>

namespace le_planners
{
    using algo::Rng;
    using algo::State;

    class Vehicle
    {
    public:
        virtual ~Vehicle() = default;

        // ---- algo::Vehicle -------------------------------------------------
        [[nodiscard]] virtual State  GetState() const                         = 0;
        virtual void                 SetState(const State& s)                 = 0;
        virtual void                 SetStateFromCfg(const Cfg& c)            = 0;
        [[nodiscard]] virtual Cfg    GetCfg() const                           = 0;
        [[nodiscard]] virtual double GetSpeed() const                         = 0;
        virtual void                 StartSteerToPosition(Rng& rng)           = 0;
        virtual void                 StartSteerToStop(Rng& rng)               = 0;
        virtual void                 SteerToPosition(const Point2& t, Rng& r) = 0;
        virtual void                 SteerToStop(const Point2& t, Rng& r)     = 0;
        virtual void                 SampleControl(Rng& rng)                  = 0;
        virtual void                 SimulateOneStep(Rng& rng)                = 0;
        [[nodiscard]] virtual bool   IsStateValid()                           = 0;
        [[nodiscard]] virtual Cfg    SampleCfg(Rng& rng) const                = 0;
        [[nodiscard]] virtual double DistanceCfg(const Cfg& a, const Cfg& b) const = 0;

        // ---- framework extras ---------------------------------------------
        /// Body polygons placed at a configuration (for collision and drawing).
        [[nodiscard]] virtual std::vector<Polygon> Footprint(const Cfg& c) const = 0;
        /// Body polygons for a full state (articulated robots override).
        [[nodiscard]] virtual std::vector<Polygon> FootprintOfState(const State& s) const;
        [[nodiscard]] virtual std::string TypeName() const = 0;

        /// Optional metrics sink (SimulateTime etc.).
        algo::Metrics* metrics = nullptr;
    };

    static_assert(algo::Vehicle<Vehicle>);

    /// Factory signature: (scene, the vehicle's options message, a member of RobotConfig).
    using VehicleRegistry = Registry<Vehicle, const Scene&, const google::protobuf::Message&>;
}

#define LE_REGISTER_VEHICLE(Class, Options, name, description) \
    LE_REGISTER_IN(::le_planners::VehicleRegistry, Class, Options, name, description)
