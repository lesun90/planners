// The trace of a run (viz/trace_writer.hpp): the lines the web viewer reads.
#include "le_planners/viz/trace_writer.hpp"

#include "le_planners/algo/debug_draw.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace le_planners::viz
{
    namespace
    {
        namespace debug = algo::debug;

        std::string TempPath(const std::string& name)
        {
            const char* dir = std::getenv("TEST_TMPDIR");
            return std::string(dir != nullptr ? dir : "/tmp") + "/" + name;
        }

        std::vector<std::string> Lines(const std::string& path)
        {
            std::ifstream            in(path);
            std::vector<std::string> lines;
            for(std::string line; std::getline(in, line);)
                lines.push_back(line);
            return lines;
        }

        int Count(const std::vector<std::string>& lines, const std::string& prefix)
        {
            int n = 0;
            for(const auto& l : lines)
                n += l.starts_with(prefix) ? 1 : 0;
            return n;
        }
    }

    TEST(TraceWriter, WritesEachIterationsEventsAfterItsMarker)
    {
        const std::string path = TempPath("events.jsonl");
        {
            TraceWriter trace(path);
            trace.OnRun("rrt_star", 7);
            debug::Layers({"sample", "neighbourhood"});
            trace.OnIteration();  // 1
            trace.OnTreeEdge(0, {0, 0}, {1, 0.5});
            debug::Point("sample", {2, -3});
            debug::Circle("neighbourhood", {1, 0.5}, 1.25);
            debug::Note("New vertex 1.");
            debug::Value("parent", 0);
            trace.OnIteration();  // 2: no events, no marker
            trace.OnIteration();  // 3
            trace.OnTreeEdgeRemoved(0, {0, 0}, {1, 0.5});
            debug::Context("action", "(move r0 d0)");
            trace.Flush();
        }
        EXPECT_EQ(Lines(path), (std::vector<std::string>{
                                   R"j(["run",{"planner":"rrt_star","seed":7}])j",
                                   R"j(["layers",["sample","neighbourhood"]])j",
                                   R"j(["i",1])j",
                                   R"j(["e",0,0,0,1,0.5])j",
                                   R"j(["d","sample","p",[2,-3]])j",
                                   R"j(["d","neighbourhood","c",[1,0.5],1.25])j",
                                   R"j(["note","New vertex 1."])j",
                                   R"j(["v","parent","0"])j",
                                   R"j(["i",3])j",
                                   R"j(["x",0,0,0,1,0.5])j",
                                   R"j(["ctx","action","(move r0 d0)"])j",
                               }));
    }

    TEST(TraceWriter, EveryWriteSaysHowFarThePlannerIs)
    {
        // A live viewer shows the iteration the planner is at, events or not.
        const std::string path = TempPath("progress.jsonl");
        TraceWriter       trace(path);
        for(int i = 0; i < 5; ++i)
            trace.OnIteration();
        trace.Flush();
        EXPECT_EQ(Lines(path), std::vector<std::string>{R"j(["i",5])j"});
        trace.Flush();  // nothing new
        EXPECT_EQ(Lines(path).size(), 1u);
    }

    TEST(TraceWriter, IsTheDebugSinkWhileItLives)
    {
        {
            TraceWriter trace(TempPath("sink.jsonl"));
            EXPECT_TRUE(debug::Enabled());
        }
        EXPECT_FALSE(debug::Enabled());
    }

    TEST(TraceWriter, DetailsStopAtTheBudgetTheTreeAndContextDoNot)
    {
        const std::string path = TempPath("budget.jsonl");
        {
            TraceWriter trace(path, /*detail_bytes=*/200);
            for(int i = 0; i < 100; ++i)
            {
                trace.OnIteration();
                trace.OnTreeEdge(0, {0, 0}, {double(i), 1});
                debug::Point("sample", {double(i), 2});
                debug::Note("an iteration");
                debug::Value("i", i);
                debug::Context("phase", i);
            }
        }
        const auto lines = Lines(path);
        EXPECT_EQ(Count(lines, R"j(["e",)j"), 100);
        EXPECT_EQ(Count(lines, R"j(["ctx",)j"), 100);
        ASSERT_EQ(Count(lines, R"j(["detail_end",)j"), 1);
        int end = 0;
        while(!lines[static_cast<std::size_t>(end)].starts_with(R"j(["detail_end",)j"))
            ++end;
        // Before the end: some details; after it: none.
        EXPECT_GT(Count({lines.begin(), lines.begin() + end}, R"j(["d",)j"), 0);
        const std::vector<std::string> after(lines.begin() + end, lines.end());
        EXPECT_EQ(Count(after, R"j(["d",)j"), 0);
        EXPECT_EQ(Count(after, R"j(["note",)j"), 0);
        EXPECT_EQ(Count(after, R"j(["v",)j"), 0);
        // Every iteration with an edge still has its marker.
        EXPECT_EQ(Count(lines, R"j(["i",)j"), 100);
    }

    TEST(TraceWriter, WritesValidJsonForAwkwardInput)
    {
        const std::string path = TempPath("escape.jsonl");
        {
            TraceWriter trace(path);
            debug::Note("say \"hi\"\\\n\tdone\x01");
            trace.OnBestPath(0, {{0, 0}, {std::numeric_limits<double>::quiet_NaN(), 1}},
                             std::numeric_limits<double>::infinity());
        }
        EXPECT_EQ(Lines(path), (std::vector<std::string>{
                                   R"j(["note","say \"hi\"\\\n\tdone\u0001"])j",
                                   R"j(["best",0,null,[0,0,null,1]])j",
                               }));
    }

    TEST(TraceWriter, ThrowsWhenTheFileCannotBeWritten)
    {
        EXPECT_THROW(TraceWriter("/proc/no/such/dir/trace.jsonl"), ConfigError);
    }
}
