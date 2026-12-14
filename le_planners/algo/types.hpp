#pragma once
// Plain value types shared by the algorithms. Standard library only.

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace le_planners::algo
{
    /// Planar point.
    using Point2 = std::array<double, 2>;

    /// Planar configuration (x, y, theta).
    using Cfg = std::array<double, 3>;

    /// Full (dynamic) state of a robot. Layout is defined by the vehicle model;
    /// algorithms treat it as an opaque value.
    using State = std::vector<double>;

    inline constexpr int    kNone          = -1;
    inline constexpr double kEpsilon       = 1e-6;
    inline constexpr double kSqrtEpsilon   = 1e-3;
    inline constexpr double kInfinity      = std::numeric_limits<double>::infinity();

    [[nodiscard]] inline double PointDistance(const Point2& a, const Point2& b)
    {
        return std::hypot(a[0] - b[0], a[1] - b[1]);
    }
    [[nodiscard]] inline double PointDistanceSquared(const Point2& a, const Point2& b)
    {
        const double dx = a[0] - b[0];
        const double dy = a[1] - b[1];
        return dx * dx + dy * dy;
    }
    [[nodiscard]] inline Point2 XY(const Cfg& c)
    {
        return {c[0], c[1]};
    }

    /// Maps theta into [low, low + 2pi).
    [[nodiscard]] inline double AngleNormalize(const double theta, const double low)
    {
        return theta - 2 * std::numbers::pi * std::floor((theta - low) / (2 * std::numbers::pi));
    }

    /// Counter-clockwise angle from one vector to another.
    [[nodiscard]] inline double VecFromToAngleCCW(const Point2& v1, const Point2& v2)
    {
        const double d = 1.0 / (std::hypot(v1[0], v1[1]) * std::hypot(v2[0], v2[1]));
        return std::atan2((v1[0] * v2[1] - v1[1] * v2[0]) * d, (v1[0] * v2[0] + v1[1] * v2[1]) * d);
    }

    /// Circular goal / waypoint: centre and radius.
    struct Disc
    {
        double x      = 0;
        double y      = 0;
        double radius = 0;
        [[nodiscard]] Point2 Center() const { return {x, y}; }
    };

    /// A goal pose (parking): the robot must end at `pose`, within
    /// `position_tol` and `heading_tol`, and, if `region` is not empty, with
    /// its footprint inside that convex polygon (counter-clockwise), such as
    /// the lines of a parking space.
    struct GoalPose
    {
        Cfg                 pose{};
        double              position_tol = 0.3;
        double              heading_tol  = 0.087;  ///< radians (5 degrees)
        std::vector<Point2> region;
    };

    /// Why a run stopped (kNone: it finished, e.g. solved, before any limit).
    enum class StopReason
    {
        kNone,
        kIterations,  ///< max_iterations: deterministic
        kTime,        ///< max_seconds: depends on machine speed
        kRequested,   ///< stop_requested (e.g. Ctrl-C)
    };

    /// What a run used, reported once when its TerminationClock ends.
    struct TerminationReport
    {
        long       ticks  = 0;  ///< iteration checks made
        StopReason reason = StopReason::kNone;
        double     seconds = 0;
        /// When reason is kTime or kRequested: running again with the same seed
        /// and max_iterations = this (and no time limit) gives the identical result.
        [[nodiscard]] long ReplayMaxIterations() const { return ticks - 1; }
    };

    /// Termination condition shared by every planner.
    ///
    /// Reproducibility: every algorithm draws randomness only from the caller's
    /// Rng, so the same seed gives the same run. The iteration limit is
    /// deterministic; the time limit is not (where it cuts depends on machine
    /// speed). `on_finish` reports where a time-limited run stopped so it can be
    /// replayed with an iteration limit.
    struct Termination
    {
        long   max_iterations = std::numeric_limits<long>::max();
        double max_seconds    = std::numeric_limits<double>::infinity();
        /// Optional external stop request (e.g. Ctrl-C), checked every iteration.
        std::function<bool()> stop_requested;
        /// Optional: called once when the run's clock ends.
        std::function<void(const TerminationReport&)> on_finish;
        /// Optional: called at the start of every iteration, before the limits are
        /// checked (e.g. to number the iterations in a viewer, or to pause a run).
        std::function<void()> on_tick;
        /// Optional: the time in seconds that max_seconds counts (default: the
        /// steady clock). A run that can pause gives a clock that stops meanwhile.
        std::function<double()> clock;
    };

    /// Tracks elapsed time and iterations against a Termination.
    class TerminationClock
    {
    public:
        explicit TerminationClock(const Termination& t) : t_(t), start_(Now()) {}
        ~TerminationClock()
        {
            if(t_.on_finish)
                t_.on_finish(TerminationReport{.ticks = iterations_, .reason = reason_, .seconds = ElapsedSeconds()});
        }
        TerminationClock(const TerminationClock&)            = delete;
        TerminationClock& operator=(const TerminationClock&) = delete;

        [[nodiscard]] double ElapsedSeconds() const { return Now() - start_; }
        /// Returns true when the run must stop. Counts one iteration per call.
        [[nodiscard]] bool Tick()
        {
            ++iterations_;
            if(t_.on_tick)
                t_.on_tick();
            return Done();
        }
        /// The iteration limit is checked first, so a run that reaches it is
        /// reported as deterministic even if the time limit also expired.
        [[nodiscard]] bool Done() const
        {
            if(iterations_ > t_.max_iterations)
                reason_ = StopReason::kIterations;
            else if(ElapsedSeconds() >= t_.max_seconds)
                reason_ = StopReason::kTime;
            else if(t_.stop_requested && t_.stop_requested())
                reason_ = StopReason::kRequested;
            else
                return false;
            return true;
        }
        [[nodiscard]] long       Iterations() const { return iterations_; }
        [[nodiscard]] StopReason Reason() const { return reason_; }

    private:
        [[nodiscard]] double Now() const
        {
            if(t_.clock)
                return t_.clock();
            return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }

        Termination        t_;
        double             start_;
        long               iterations_ = 0;
        mutable StopReason reason_     = StopReason::kNone;
    };

    /// Named counters/timers reported by algorithms.
    struct Metrics
    {
        std::map<std::string, double> values;
        void Add(const std::string& key, const double v) { values[key] += v; }
        void Set(const std::string& key, const double v) { values[key] = v; }
        [[nodiscard]] double Get(const std::string& key) const
        {
            const auto it = values.find(key);
            return it == values.end() ? 0.0 : it->second;
        }
    };

    /// Simple scoped timer that adds elapsed seconds to a metric on destruction.
    class ScopedTimer
    {
    public:
        ScopedTimer(Metrics* m, std::string key)
            : m_(m), key_(std::move(key)), start_(std::chrono::steady_clock::now())
        {
        }
        ~ScopedTimer()
        {
            if(m_)
                m_->Add(key_, std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count());
        }
        ScopedTimer(const ScopedTimer&)            = delete;
        ScopedTimer& operator=(const ScopedTimer&) = delete;

    private:
        Metrics*                              m_;
        std::string                           key_;
        std::chrono::steady_clock::time_point start_;
    };
}
