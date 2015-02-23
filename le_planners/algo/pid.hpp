#pragma once
// PID controller.
// Standard library only.


namespace le_planners::algo
{
    // PID controller.
    struct Pid
    {
        double kp = 10;
        double ki = 0.1;
        double kd = 0.1;
        double desired         = 0;
        double error_integral  = 0;
        double error_previous  = 0;

        void Reset() { error_integral = error_previous = 0; }
        [[nodiscard]] double Update(const double current, const double dt)
        {
            const double error = desired - current;
            error_integral += error * dt;
            const double u = kp * error + ki * error_integral + kd * (error - error_previous) / dt;
            error_previous = error;
            return u;
        }
    };
}
