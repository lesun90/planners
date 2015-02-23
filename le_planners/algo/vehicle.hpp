#pragma once
// The Vehicle concept: what the kinodynamic planners need from a robot model.
//
// A vehicle is a *stateful* simulator: it holds a current state, can be steered
// towards a target position with a feedback controller, and can be stepped
// forward in time. Planners set the state from a tree vertex, steer/step a few
// times, and record the resulting states. Any type with these members works:
// the framework's car/snake/Bullet models, or your own.

#include "le_planners/algo/random.hpp"
#include "le_planners/algo/types.hpp"

#include <concepts>

namespace le_planners::algo
{
    template <typename V>
    concept Vehicle = requires(V& v, const V& cv, const State& s, const Cfg& c, const Point2& target, Rng& rng) {
        // state access
        { cv.GetState() } -> std::convertible_to<State>;
        v.SetState(s);
        v.SetStateFromCfg(c);
        { cv.GetCfg() } -> std::convertible_to<Cfg>;
        { cv.GetSpeed() } -> std::convertible_to<double>;
        // control
        v.StartSteerToPosition(rng);
        v.StartSteerToStop(rng);
        v.SteerToPosition(target, rng);
        v.SteerToStop(target, rng);
        v.SampleControl(rng);
        // simulation and validity
        v.SimulateOneStep(rng);
        { v.IsStateValid() } -> std::convertible_to<bool>;
        // sampling / metric over configurations
        { v.SampleCfg(rng) } -> std::convertible_to<Cfg>;
        { cv.DistanceCfg(c, c) } -> std::convertible_to<double>;
    };

    /// True when the vehicle's position is within `tol` of `target`
    template <Vehicle V>
    [[nodiscard]] bool HasReachedPosition(const V& v, const Point2& target, const double tol)
    {
        return PointDistanceSquared(XY(v.GetCfg()), target) <= tol * tol;
    }
}
