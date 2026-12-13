// The debug drawing API (algo/debug_draw.hpp): what a sink receives, and that
// nothing happens without one.
#include "le_planners/algo/debug_draw.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace le_planners::algo::testing
{
    namespace
    {
        namespace debug = algo::debug;

        /// Keeps everything it receives as text, one entry per call.
        class Recorder final : public debug::Sink
        {
        public:
            Recorder() { debug::SetSink(this); }
            ~Recorder() override { debug::SetSink(nullptr); }

            void Draw(const debug::Shape& s) override
            {
                std::string e = std::string(s.layer) + " kind=" + std::to_string(static_cast<int>(s.kind)) +
                                " n=" + std::to_string(s.points.size());
                for(const auto& p : s.points)
                    e += " (" + std::to_string(p[0]) + "," + std::to_string(p[1]) + ")";
                if(s.kind == debug::Kind::kCircle)
                    e += " r=" + std::to_string(s.radius);
                if(!s.text.empty())
                    e += " text=" + std::string(s.text);
                calls.push_back(e);
            }
            void Note(const std::string_view text) override { calls.push_back("note " + std::string(text)); }
            void Value(const std::string_view key, const std::string_view value, const bool sticky) override
            {
                calls.push_back(std::string(sticky ? "ctx " : "value ") + std::string(key) + "=" + std::string(value));
            }
            void Layers(const std::span<const std::string_view> names) override
            {
                std::string e = "layers";
                for(const auto n : names)
                    e += " " + std::string(n);
                calls.push_back(e);
            }

            std::vector<std::string> calls;
        };
    }

    TEST(DebugDraw, WithoutASinkNothingIsEnabled)
    {
        ASSERT_FALSE(debug::Enabled());
        // Every call returns at once.
        debug::Layers({"a"});
        debug::Point("a", {1, 2});
        debug::Circle("a", {1, 2}, 3);
        debug::Note("nobody listens");
        debug::Value("k", 1);
        debug::Context("k", "v");
    }

    TEST(DebugDraw, TheSinkReceivesShapes)
    {
        Recorder rec;
        ASSERT_TRUE(debug::Enabled());
        const std::vector<Point2> pts = {{0, 0}, {1, 0}, {2, 1}};
        debug::Layers({"sample", "neighbourhood"});
        debug::Point("sample", {1, 2});
        debug::Points("sample", pts);
        debug::Line("edge", {0, 0}, {3, 4});
        debug::Circle("neighbourhood", {1, 1}, 2.5);
        debug::Path("path", pts);
        debug::Label("task", {5, 6}, "pick b1");
        EXPECT_EQ(rec.calls, (std::vector<std::string>{
                                 "layers sample neighbourhood",
                                 "sample kind=0 n=1 (1.000000,2.000000)",
                                 "sample kind=0 n=3 (0.000000,0.000000) (1.000000,0.000000) (2.000000,1.000000)",
                                 "edge kind=1 n=2 (0.000000,0.000000) (3.000000,4.000000)",
                                 "neighbourhood kind=2 n=1 (1.000000,1.000000) r=2.500000",
                                 "path kind=3 n=3 (0.000000,0.000000) (1.000000,0.000000) (2.000000,1.000000)",
                                 "task kind=4 n=1 (5.000000,6.000000) text=pick b1",
                             }));
    }

    TEST(DebugDraw, EmptyPointsAndShortPathsAreSkipped)
    {
        Recorder rec;
        debug::Points("sample", {});
        const Point2 one[1] = {{1, 1}};
        debug::Path("path", one);
        EXPECT_TRUE(rec.calls.empty());
    }

    TEST(DebugDraw, ValuesAreThisIterationContextHolds)
    {
        Recorder rec;
        debug::Note("New vertex 4.");
        debug::Value("parent", 3);
        debug::Value("cost", 12.3456789);
        debug::Value("reason", "blocked");
        debug::Value("big", 1234567890123LL);
        debug::Context("action", std::string("(move r0 r1 d0)"));
        debug::Context("best cost", 49.89041);
        debug::Context("action", "");
        EXPECT_EQ(rec.calls, (std::vector<std::string>{
                                 "note New vertex 4.",
                                 "value parent=3",
                                 "value cost=12.3457",  // 6 significant digits
                                 "value reason=blocked",
                                 "value big=1234567890123",  // integers exactly
                                 "ctx action=(move r0 r1 d0)",
                                 "ctx best cost=49.8904",
                                 "ctx action=",  // removes the key
                             }));
    }

    TEST(DebugDraw, ResettingTheSinkStopsDelivery)
    {
        std::vector<std::string> calls;
        {
            Recorder rec;
            debug::Note("seen");
            calls = rec.calls;
        }
        EXPECT_FALSE(debug::Enabled());
        debug::Note("not seen");
        EXPECT_EQ(calls, std::vector<std::string>{"note seen"});
    }
}
