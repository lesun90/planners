// Command-line changes to a RunConfig (le_planners/io/overrides.hpp), and .conf files.
#include "le_planners/core/config.hpp"
#include "le_planners/io/loaders.hpp"
#include "le_planners/io/overrides.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

namespace le_planners::io
{
    namespace
    {
        config::RunConfig Apply(config::RunConfig cfg, const std::string& assignment)
        {
            ApplyOverride(cfg, assignment);
            return cfg;
        }

        config::RunConfig Coop()
        {
            config::RunConfig cfg;
            (void)cfg.mutable_coop();
            return cfg;
        }

        std::string ErrorOf(const config::RunConfig& cfg, const std::string& assignment)
        {
            try
            {
                (void)Apply(cfg, assignment);
            }
            catch(const ConfigError& e)
            {
                return e.what();
            }
            ADD_FAILURE() << "expected ConfigError for " << assignment;
            return "";
        }
    }

    TEST(Overrides, TopLevelAndNestedFields)
    {
        config::RunConfig cfg = Apply({}, "seed=3");
        EXPECT_EQ(cfg.seed(), 3U);
        cfg = Apply(cfg, "termination.max_seconds=30.5");
        EXPECT_DOUBLE_EQ(cfg.termination().max_seconds(), 30.5);
        cfg = Apply(cfg, "scene.multi_robot.num_robots=3");
        EXPECT_EQ(cfg.scene().multi_robot().num_robots(), 3);
    }

    TEST(Overrides, DoesNotSwitchTheSceneKind)
    {
        config::RunConfig cfg;
        cfg.mutable_scene()->mutable_follow()->set_obstacles_file("o.txt");
        EXPECT_THROW((void)Apply(cfg, "scene.multi_robot.num_robots=3"), ConfigError);
        EXPECT_EQ(Apply(cfg, "scene.follow.grid_dims=64").scene().follow().grid_dims(), 64);
        // Replacing the whole member is explicit, so it is allowed.
        EXPECT_TRUE(Apply(cfg, "scene.multi_robot={scene_file: \"s.txt\"}").scene().has_multi_robot());
    }

    TEST(Overrides, StringsNeedNoQuotes)
    {
        EXPECT_EQ(Apply({}, "scene.multi_robot.query_file=data/q.txt").scene().multi_robot().query_file(),
                  "data/q.txt");
        EXPECT_EQ(Apply({}, "name=\"a b\"").name(), "a b");
    }

    TEST(Overrides, PlannerFieldShortAndLongForms)
    {
        config::RunConfig cfg = Apply(Coop(), "min_steps=30");
        cfg                   = Apply(cfg, "coop.max_steps=50");
        cfg                   = Apply(cfg, "robot.car.max_velocity=6");
        EXPECT_EQ(cfg.coop().min_steps(), 30);  // earlier changes are kept
        EXPECT_EQ(cfg.coop().max_steps(), 50);
        EXPECT_DOUBLE_EQ(cfg.coop().robot().car().max_velocity(), 6);
        // A planner field needs a planner.
        EXPECT_NE(ErrorOf({}, "min_steps=30").find("select one"), std::string::npos);
    }

    TEST(Overrides, DoesNotSwitchThePlanner)
    {
        const std::string e = ErrorOf(Coop(), "rrt.goal_bias=0.1");
        EXPECT_NE(e.find("selects coop"), std::string::npos) << e;
        EXPECT_TRUE(Apply(Coop(), "rrt={goal_bias: 0.1}").has_rrt());  // explicit
    }

    TEST(Overrides, SelectsComponentsByName)
    {
        config::RunConfig cfg = Apply(Coop(), "coop.search.coop_astar.depth=3");
        EXPECT_EQ(cfg.coop().search().coop_astar().depth(), 3);
        cfg = Apply(cfg, "search.sipp={}");
        EXPECT_TRUE(cfg.coop().search().has_sipp());
        EXPECT_FALSE(cfg.coop().search().has_coop_astar());

        cfg = Apply(cfg, "abstraction.prm.num_neighbors=12");
        const std::string e = ErrorOf(cfg, "abstraction.tri.max_area=50");
        EXPECT_NE(e.find("coop.abstraction selects prm"), std::string::npos) << e;
        cfg = Apply(cfg, "abstraction.tri={max_area: 50}");
        EXPECT_DOUBLE_EQ(cfg.coop().abstraction().tri().max_area(), 50);
    }

    TEST(Overrides, RepeatedFieldIsReplaced)
    {
        config::RunConfig cfg = Apply({}, "scene.follow.waypoints=[{x: 1 y: 2 radius: 3}, {x: 4 y: 5 radius: 6}]");
        cfg                   = Apply(cfg, "scene.follow.waypoints=[{x: 7 y: 8 radius: 9}]");
        ASSERT_EQ(cfg.scene().follow().waypoints_size(), 1);
        EXPECT_DOUBLE_EQ(cfg.scene().follow().waypoints(0).x(), 7);
    }

    TEST(Overrides, ErrorsNameTheValidFields)
    {
        const std::string e = ErrorOf(Coop(), "min_stesp=20");
        EXPECT_NE(e.find("coop.min_stesp"), std::string::npos) << e;
        EXPECT_NE(e.find("min_steps"), std::string::npos) << e;
        EXPECT_THROW((void)Apply(Coop(), "min_steps=fast"), ConfigError);                // not a number
        EXPECT_THROW((void)Apply(Coop(), "seed"), ConfigError);                          // no '='
        EXPECT_THROW((void)Apply(Coop(), "termination..max_seconds=1"), ConfigError);    // empty name
        EXPECT_THROW((void)Apply(Coop(), "seed.x=1"), ConfigError);                      // not a message
        EXPECT_THROW((void)Apply(Coop(), "search.astar={}"), ConfigError);               // unknown search
    }

    TEST(SelectPlanner, SelectsKeepsOrRefuses)
    {
        config::RunConfig cfg;
        SelectPlanner(cfg, "coop");
        EXPECT_EQ(PlannerName(cfg), "coop");
        cfg.mutable_coop()->set_min_steps(30);
        SelectPlanner(cfg, "coop");  // same planner: its config is kept
        EXPECT_EQ(cfg.coop().min_steps(), 30);
        EXPECT_THROW(SelectPlanner(cfg, "rrt"), ConfigError);
        EXPECT_THROW(SelectPlanner(cfg, "scene"), ConfigError);  // a field, but not a planner
        EXPECT_EQ(PlannerName({}), "");
        EXPECT_EQ(PlannerConfig({}), nullptr);
    }

    TEST(ConfFile, ReadsTextFormatWithComments)
    {
        const char* tmp  = std::getenv("TEST_TMPDIR");
        const auto  path = std::filesystem::path(tmp != nullptr ? tmp : "/tmp") / "run.conf";
        std::ofstream(path) << R"(# A comment
          seed: 7
          termination { max_seconds: 12 }
          scene { multi_robot { scene_file: "s.txt" query_file: "q.txt" num_robots: 2 } }
          coop {
            search { sipp {} }   # the search
            min_steps: 30
          })";
        const config::RunConfig cfg = LoadRunConfig(path.string());
        EXPECT_EQ(cfg.seed(), 7U);
        EXPECT_DOUBLE_EQ(cfg.termination().max_seconds(), 12);
        EXPECT_EQ(cfg.scene().multi_robot().num_robots(), 2);
        EXPECT_TRUE(cfg.coop().search().has_sipp());
        EXPECT_EQ(cfg.coop().min_steps(), 30);

        std::ofstream(path) << "seed: 7 sede: 1";
        EXPECT_THROW((void)LoadRunConfig(path.string()), ConfigError);  // unknown field
        std::ofstream(path) << "coop {} rrt {}";
        EXPECT_THROW((void)LoadRunConfig(path.string()), ConfigError);  // two planners
    }

    TEST(Selected, GivesTheMemberOrTheDefault)
    {
        config::CoopConfig c;
        auto               s = Selected(c.search(), "coop_astar");
        EXPECT_EQ(s.name, "coop_astar");
        c.mutable_search()->mutable_sipp();
        s = Selected(c.search(), "coop_astar");
        EXPECT_EQ(s.name, "sipp");
        EXPECT_EQ(s.options->GetDescriptor(), config::SippOptions::descriptor());
        EXPECT_THROW((void)Selected(config::SearchConfig{}, "astar"), ConfigError);  // no such default
    }
}
