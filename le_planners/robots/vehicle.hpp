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

    /// A solid piece of a vehicle, for display only: a box (body, trailer link,
    /// arm), a wheel (a cylinder whose axis is the part's local y axis) or a
    /// cylinder standing upright (a round body, a gripper plate), placed in the
    /// world. 3-D viewers draw a vehicle as its parts; the first part is the
    /// body.
    struct VisualPart
    {
        enum class Shape
        {
            kBox,
            kWheel,
            kCylinder,  ///< axis vertical; length = width = diameter
        };
        std::string name;  ///< the same piece has the same name in every state
        Shape       shape  = Shape::kBox;
        double      x      = 0;  ///< centre
        double      y      = 0;
        double      z      = 0;
        double      yaw    = 0;  ///< rotation about the vertical axis
        double      length = 0;  ///< extent along the local x axis (wheel: diameter)
        double      width  = 0;  ///< extent along the local y axis (wheel: thickness)
        double      height = 0;  ///< extent along z (wheel: diameter)
    };

    /// Each polygon (placed in the world) as a box on four wheels, inside the
    /// polygon and aligned with its longest edge, which points along `heading`.
    [[nodiscard]] std::vector<VisualPart> BoxesOnWheels(const std::vector<Polygon>& footprint, double heading);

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
        /// The vehicle's look in state `s`. Default: BoxesOnWheels of FootprintOfState.
        [[nodiscard]] virtual std::vector<VisualPart> VisualParts(const State& s) const;

        /// Optional metrics sink (SimulateTime etc.).
        algo::Metrics* metrics = nullptr;
    };

    static_assert(algo::Vehicle<Vehicle>);

    /// Factory signature: (scene, the vehicle's options message, a member of RobotConfig).
    using VehicleRegistry = Registry<Vehicle, const Scene&, const google::protobuf::Message&>;
}

#define LE_REGISTER_VEHICLE(Class, Options, name, description) \
    LE_REGISTER_IN(::le_planners::VehicleRegistry, Class, Options, name, description)
