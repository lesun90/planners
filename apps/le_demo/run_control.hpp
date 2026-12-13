#pragma once
// Pause, step and stop a running planner from outside (the viewer page's
// control bar), and keep the run's clock without the time it was paused.
//
// Every planner calls Termination::on_tick once per iteration; le_demo points
// it at Tick(), which can wait there. Commands arrive on a Unix socket, one
// line each, and each gets one line of JSON back (the state):
//
//   status            the state only
//   pause             wait before the next iteration
//   step N            run N iterations, then wait (N >= 1, default 1)
//   continue          run on
//   stop              stop the planner (as Ctrl-C does)
//
//   {"phase": "planning", "state": "paused", "iteration": 42, "left": 0}
//
// phase: planning | playing | finished; state: running | paused | stepping;
// iteration: the iteration that runs (or, when paused, runs next).

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace le_demo
{
    class RunControl
    {
    public:
        /// `socket_path` empty: no commands (the clock and pause_at still work,
        /// but nothing can end a pause). `pause_at` >= 0: pause after that many
        /// iterations. `stop` stops the planner; `stopped` tells if it was.
        RunControl(std::string socket_path, long pause_at, std::function<void()> stop, std::function<bool()> stopped);
        ~RunControl();
        RunControl(const RunControl&)            = delete;
        RunControl& operator=(const RunControl&) = delete;

        /// Seconds since the run started, without the paused time.
        [[nodiscard]] double Seconds() const;
        /// Seconds the run has been paused.
        [[nodiscard]] double PausedSeconds() const;
        /// The start of an iteration (planner thread). Waits while paused.
        void Tick();
        /// "planning" (the start), "playing" (the solution) or "finished".
        void SetPhase(const std::string& phase);

        /// Called on the planner thread before Tick waits (a pause): the
        /// viewer's trace is written out then, so the page shows the pause.
        std::function<void()> before_wait;

    private:
        enum class Mode
        {
            kRunning,
            kPaused,
            kStepping,
        };

        void        Serve();
        std::string Command(const std::string& line);
        std::string State() const;  // holds mutex_

        using Clock = std::chrono::steady_clock;
        const std::string           socket_path_;
        const long                  pause_at_;
        const std::function<void()> stop_;
        const std::function<bool()> stopped_;
        const Clock::time_point     start_ = Clock::now();

        mutable std::mutex      mutex_;
        std::condition_variable wake_;
        Mode                    mode_      = Mode::kRunning;
        long                    iteration_ = 0;
        long                    left_      = 0;  // kStepping: iterations still to run
        std::string             phase_     = "planning";
        Clock::duration         paused_{};       // total, of the pauses that ended
        Clock::time_point       pause_start_;    // of the current pause
        bool                    waiting_ = false;

        int               listen_fd_ = -1;
        std::atomic<bool> quit_{false};
        std::thread       server_;
    };
}
