// Example: PID controller.
#include "le_planners/algo/pid.hpp"
#include <vector>

#include <gtest/gtest.h>

namespace le_planners::algo
{
    TEST(Pid, DrivesTowardsTheSetPoint)
    {
        Pid pid{.kp = 1.0, .ki = 0.0, .kd = 0.0};
        pid.desired = 10;
        double x    = 0;
        for(int i = 0; i < 50; ++i)
            x += 0.2 * pid.Update(x, 0.1);
        EXPECT_NEAR(x, 10, 1e-3);
    }
}
