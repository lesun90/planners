// le_tools: utilities around the planners.
//
//   le_tools generate-queries --scene=data/multi_robot/case1/case1.txt --robots=4 --count=10 --out=out/queries
//
// generate-queries writes random start/goal
// pairs with clearance from obstacles, start-goal distance in [15, 25], and at
// least 5 between any two starts/goals.
#include "le_planners/algo/random.hpp"
#include "le_planners/io/loaders.hpp"
#include "le_planners/io/paths.hpp"

#include <gflags/gflags.h>
#include <glog/logging.h>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>

DEFINE_string(scene, "", "Multi-robot scene file");
DEFINE_int32(robots, 4, "Robots per query");
DEFINE_int32(count, 1, "Number of query files");
DEFINE_string(out, "out/queries", "Output directory");
DEFINE_int64(seed, 1, "Random seed");

namespace
{
    int GenerateQueries(const le_planners::io::PathResolver& paths)
    {
        using namespace le_planners;
        config::MultiRobotScene src;
        src.set_scene_file(FLAGS_scene);
        // the loader needs a query file; generate against the scene only
        const std::string tmp = (std::filesystem::temp_directory_path() / "le_empty_query.txt").string();
        std::ofstream(tmp) << "Robots 0\nGoals 0\n";
        src.set_query_file(tmp);
        const Scene scene = io::LoadMultiRobotScene(src, paths);

        constexpr double kDistToOther = 5, kMinDistToObs = 2, kMinRobotGoal = 15, kMaxRobotGoal = 25;
        algo::Rng        rng(static_cast<std::uint64_t>(FLAGS_seed));
        std::filesystem::create_directories(FLAGS_out);
        auto clear = [&](const Point2& c)
        { return scene.Distance(Polygon::FromBox(c[0] - 0.5, c[1] - 0.5, c[0] + 0.5, c[1] + 0.5)) >= kMinDistToObs; };
        for(int q = 0; q < FLAGS_count; ++q)
        {
            std::vector<Point2> starts, goals;
            long                attempts = 0;
            while(static_cast<int>(starts.size()) < FLAGS_robots)
            {
                if(++attempts > 1000000)
                {
                    LOG(ERROR) << "could not place " << FLAGS_robots << " robots";
                    return 1;
                }
                const Point2 s{algo::UniformReal(rng, scene.Min()[0], scene.Max()[0]), algo::UniformReal(rng, scene.Min()[1], scene.Max()[1])};
                const Point2 g{algo::UniformReal(rng, scene.Min()[0], scene.Max()[0]), algo::UniformReal(rng, scene.Min()[1], scene.Max()[1])};
                if(!clear(s) || !clear(g))
                    continue;
                const double d = algo::PointDistance(s, g);
                if(d < kMinRobotGoal || d > kMaxRobotGoal)
                    continue;
                bool ok = true;
                for(const auto& o : starts)
                    ok = ok && algo::PointDistance(s, o) >= kDistToOther && algo::PointDistance(g, o) >= kDistToOther;
                for(const auto& o : goals)
                    ok = ok && algo::PointDistance(s, o) >= kDistToOther && algo::PointDistance(g, o) >= kDistToOther;
                if(!ok)
                    continue;
                starts.push_back(s);
                goals.push_back(g);
            }
            const auto    file = std::filesystem::path(FLAGS_out) / ("query" + std::to_string(q) + ".txt");
            std::ofstream out(file);
            out << "Robots " << FLAGS_robots << "\n";
            for(const auto& s : starts)
                out << s[0] << " " << s[1] << " " << algo::UniformReal(rng, -std::numbers::pi, std::numbers::pi) << "\n";
            out << "Goals " << FLAGS_robots << "\n";
            for(const auto& g : goals)
                out << g[0] << " " << g[1] << " 2.5\n";
            LOG(INFO) << "wrote " << file.string();
        }
        return 0;
    }
}

int main(int argc, char** argv)
{
    gflags::SetUsageMessage("le_tools generate-queries --scene=<scene.txt> [--robots=N --count=K --out=DIR]");
    FLAGS_logtostderr = true;
    gflags::ParseCommandLineFlags(&argc, &argv, true);
    google::InitGoogleLogging(argv[0]);
    if(argc < 2)
    {
        std::cerr << gflags::ProgramUsage() << "\n";
        return 1;
    }
    try
    {
        const le_planners::io::PathResolver paths(argv[0]);
        const std::string           cmd = argv[1];
        if(cmd == "generate-queries")
            return GenerateQueries(paths);
        std::cerr << "unknown command: " << cmd << "\n" << gflags::ProgramUsage() << "\n";
        return 1;
    }
    catch(const std::exception& e)
    {
        LOG(ERROR) << e.what();
        return 1;
    }
}
