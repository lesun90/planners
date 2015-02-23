// Example: RK4 integration and constant-acceleration time steps.
#include "le_planners/algo/integration.hpp"
#include <cmath>
#include <span>
#include <vector>

#include <gtest/gtest.h>

namespace le_planners::algo
{
    TEST(Rk4, IntegratesExponentialDecay)
    {
        // ds/dt = -s, s(0) = 1  =>  s(1) = e^-1
        std::vector<double> s{1.0}, next(1);
        for(int i = 0; i < 10; ++i)
        {
            Rk4Step(s, 0.1, [](std::span<const double> x, double, std::span<double> dx) { dx[0] = -x[0]; }, next);
            s = next;
        }
        EXPECT_NEAR(s[0], std::exp(-1.0), 1e-6);
    }

    TEST(TimeStep, ConstantVelocityAndAcceleration)
    {
        EXPECT_DOUBLE_EQ(TimeStepConstantAcceleration(2.0, 0.0, 4.0), 2.0);       // d / v
        EXPECT_NEAR(TimeStepConstantAcceleration(0.0, 2.0, 1.0), 1.0, 1e-12);      // d = a t^2 / 2
    }
}
