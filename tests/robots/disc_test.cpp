// The round robot (robots/disc.hpp): it goes where it is steered, in any
// direction, and its heading does not change what it collides with.
#include "le_planners/robots/disc.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

namespace le_planners
{
    namespace
    {
        /// 20 x 20, with a 2 x 2 obstacle at (10, 10).
        Scene Room()
        {
            Scene s;
            s.grid = geometry::Grid2(4, 4, 0, 0, 20, 20);
            s.obstacles.push_back(Polygon::FromBox(9, 9, 11, 11));
            return s;
        }
    }

    TEST(Disc, SteersStraightToItsTarget)
    {
        const Scene scene = Room();
        DiscVehicle v(scene, 1.0, 4.0, 0.05);
        algo::Rng   rng(1);
        v.SetStateFromCfg({2, 2, 0});
        v.StartSteerToPosition(rng);
        const Point2 target{2, 15};  // straight up: sideways for a heading of 0
        for(int i = 0; i < 400 && !algo::HasReachedPosition(v, target, 0.01); ++i)
        {
            v.SteerToPosition(target, rng);
            v.SimulateOneStep(rng);
            EXPECT_NEAR(v.GetCfg()[0], 2, 1e-9);  // never off the line
        }
        EXPECT_TRUE(algo::HasReachedPosition(v, target, 0.01));
        EXPECT_NEAR(v.GetCfg()[2], std::numbers::pi / 2, 1e-9);  // it faces the way it went
    }

    TEST(Disc, CollidesTheSameWhateverItsHeading)
    {
        const Scene scene = Room();
        DiscVehicle v(scene, 1.0, 4.0, 0.05);
        for(const double th : {0.0, 0.7, 2.0, -1.3})
        {
            v.SetStateFromCfg({7.5, 10, th});  // 1.5 from the obstacle
            EXPECT_TRUE(v.IsStateValid());
            v.SetStateFromCfg({8.2, 10, th});  // 0.8 from it
            EXPECT_FALSE(v.IsStateValid());
        }
    }

    TEST(Disc, DistanceIgnoresTheHeading)
    {
        const Scene       scene = Room();
        const DiscVehicle v(scene, 1.0, 4.0, 0.05);
        EXPECT_DOUBLE_EQ(v.DistanceCfg({0, 0, 0}, {3, 4, 2}), 5.0);
    }

    TEST(Disc, LooksLikeACylinderOfItsRadius)
    {
        const Scene       scene = Room();
        const DiscVehicle v(scene, 1.5, 4.0, 0.05);
        const auto        parts = v.VisualParts({3, 4, 0.5, 0, 0});
        ASSERT_EQ(parts.size(), 1u);
        EXPECT_EQ(parts[0].shape, VisualPart::Shape::kCylinder);
        EXPECT_DOUBLE_EQ(parts[0].length, 3.0);
        EXPECT_DOUBLE_EQ(parts[0].x, 3.0);
    }

    TEST(Disc, RejectsANonPositiveRadius)
    {
        const Scene scene = Room();
        EXPECT_THROW(DiscVehicle(scene, 0.0, 4.0, 0.05), ConfigError);
    }
}
