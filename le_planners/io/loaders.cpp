#include "le_planners/io/loaders.hpp"

#include "le_planners/algo/geometry2d.hpp"
#include "le_planners/core/config.hpp"

#include <google/protobuf/io/tokenizer.h>
#include <google/protobuf/text_format.h>
#include <glog/logging.h>

#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>

namespace le_planners::io
{
    namespace
    {
        std::ifstream Open(const std::string& path)
        {
            std::ifstream in(path);
            if(!in)
                throw ConfigError("cannot open " + path);
            return in;
        }

        void Expect(std::istream& in, const std::string& what, const std::string& file)
        {
            if(!in)
                throw ConfigError(file + ": expecting " + what);
        }

        class ErrorCollector : public google::protobuf::io::ErrorCollector
        {
        public:
            std::string errors;
            void RecordError(int line, int column, std::string_view message) override
            {
                errors += "  line " + std::to_string(line + 1) + ":" + std::to_string(column + 1) + ": " +
                          std::string(message) + "\n";
            }
        };

        /// Paints the tubes of a follow scene on the floor: the outline of the
        /// region the follow planner keeps its tree in (FollowTube::IsInside):
        /// the disc around the first waypoint, and the points within
        /// waypoint i's radius of the segment from waypoint i - 1 to i. Each
        /// waypoint but the first and the last (the goal) gets its number.
        void PaintTubes(const std::vector<algo::Disc>& w, Scene& scene)
        {
            constexpr double kStep = 0.1;  // metres between outline points
            // Squared distance from p to tube i, less its radius squared: < 0 inside.
            const auto inside = [&](const std::size_t i, const Point2& p)
            {
                const double d = i == 0 ? algo::PointDistanceSquared(p, w[0].Center())
                                        : algo::PointSegmentDistanceSquared(p, w[i - 1].Center(), w[i].Center());
                return d < w[i].radius * w[i].radius - 1e-6;
            };
            for(std::size_t i = 0; i < w.size(); ++i)
            {
                // The boundary of tube i as a closed loop: a side, an arc round
                // waypoint i, the other side, an arc round waypoint i - 1.
                const Point2 a = w[i == 0 ? 0 : i - 1].Center(), b = w[i].Center();
                const double r = w[i].radius, heading = std::atan2(b[1] - a[1], b[0] - a[0]);
                std::vector<Point2> loop;
                const auto arc = [&](const Point2& c, const double from)
                {
                    const int n = std::max(8, static_cast<int>(std::numbers::pi * r / kStep));
                    for(int k = 0; k <= n; ++k)
                    {
                        const double t = from + std::numbers::pi * k / n;
                        loop.push_back({c[0] + r * std::cos(t), c[1] + r * std::sin(t)});
                    }
                };
                arc(b, heading - std::numbers::pi / 2);
                arc(a, heading + std::numbers::pi / 2);
                loop.push_back(loop.front());
                // Keep the parts that no other tube covers; densify the sides.
                std::vector<Point2> run;
                const auto flush = [&]
                {
                    if(run.size() >= 2)
                        scene.markings.push_back(run);
                    run.clear();
                };
                for(std::size_t k = 0; k + 1 < loop.size(); ++k)
                {
                    const Point2 p = loop[k], q = loop[k + 1];
                    const int    n = std::max(1, static_cast<int>(std::hypot(q[0] - p[0], q[1] - p[1]) / kStep));
                    for(int m = 0; m < n; ++m)
                    {
                        const Point2 x{p[0] + (q[0] - p[0]) * m / n, p[1] + (q[1] - p[1]) * m / n};
                        bool covered = false;
                        for(std::size_t j = 0; j < w.size() && !covered; ++j)
                            covered = j != i && inside(j, x);
                        if(covered)
                            flush();
                        else
                            run.push_back(x);
                    }
                }
                flush();
                if(i > 0 && i + 1 < w.size())
                    scene.labels.push_back({b, std::to_string(i)});
            }
        }
    }

    void LoadTextProto(const std::string& path, google::protobuf::Message& msg)
    {
        std::ifstream     in = Open(path);
        std::stringstream ss;
        ss << in.rdbuf();
        google::protobuf::TextFormat::Parser parser;
        ErrorCollector                       errors;
        parser.RecordErrorsTo(&errors);
        if(!parser.ParseFromString(ss.str(), &msg))
            throw ConfigError("invalid " + std::string(msg.GetTypeName()) + " in " + path + ":\n" + errors.errors);
    }

    config::RunConfig LoadRunConfig(const std::string& path)
    {
        config::RunConfig cfg;
        LoadTextProto(path, cfg);
        return cfg;
    }

    Polygon ReadPolygon(std::istream& in, const bool with_heights)
    {
        int n = 0;
        in >> n;
        if(!in || n < 0)
            throw ConfigError("expecting number of polygon vertices");
        std::vector<Point2> v(static_cast<std::size_t>(n));
        for(auto& p : v)
            in >> p[0] >> p[1];
        if(!in)
            throw ConfigError("expecting polygon coordinates");
        if(with_heights)
        {
            int h = 0;
            in >> h;
            for(int i = 0; i < h; ++i)
            {
                double z = 0;
                in >> z;
            }
            if(!in)
                throw ConfigError("expecting polygon heights");
        }
        Polygon poly(std::move(v));
        poly.MakeCCW();
        return poly;
    }

    Scene LoadMultiRobotScene(const config::MultiRobotScene& src, const PathResolver& paths)
    {
        Scene             scene;
        const std::string sf = paths.Resolve(src.scene_file());
        std::ifstream     in = Open(sf);
        std::string       kw;
        double            minx = 0, miny = 0, maxx = 0, maxy = 0;
        int               dx = 0, dy = 0;
        in >> kw >> minx >> miny >> maxx >> maxy >> dx >> dy;
        Expect(in, "Grid2 minx miny maxx maxy dimx dimy", sf);
        scene.grid = geometry::Grid2(dx, dy, minx, miny, maxx, maxy);

        CameraHint cam;
        std::array<double, 3> right{}, forward{};
        in >> kw;  // SceneView
        in >> kw >> cam.eye[0] >> cam.eye[1] >> cam.eye[2];
        in >> kw >> cam.center[0] >> cam.center[1] >> cam.center[2];
        in >> kw >> right[0] >> right[1] >> right[2];
        in >> kw >> forward[0] >> forward[1] >> forward[2];
        Expect(in, "SceneView data", sf);
        scene.camera = cam;

        std::string ground, obstacles;
        in >> kw >> ground >> kw >> obstacles;
        Expect(in, "GroundFile / ObstaclesFile", sf);
        if(ground != "none" || obstacles != "none")
            throw ConfigError(sf + ": mesh ground/obstacle files are not supported");
        int nobs = 0;
        in >> kw >> nobs;
        Expect(in, "Obstacles n", sf);
        for(int i = 0; i < nobs; ++i)
            scene.obstacles.push_back(ReadPolygon(in, /*with_heights=*/true));
        // Boundary walls of thickness t outside the grid.
        const double t = src.has_boundary_thickness() ? src.boundary_thickness() : 0.5;
        scene.AddBoundaryWalls(minx - t / 2, miny - t / 2, maxx + t / 2, maxy + t / 2, t);

        const std::string qf = paths.Resolve(src.query_file());
        std::ifstream     q  = Open(qf);
        int               nr = 0;
        q >> kw >> nr;
        Expect(q, "Robots n", qf);
        // Two layouts. "Robots n", n starts, "Goals n", n goals (data/multi_robot);
        // or "Robots n", then one start line and one goal line per robot, with
        // no "Goals" header (data/multi_robot_icaps17).
        const std::streampos body = q.tellg();
        for(int i = 0; i < nr; ++i)
        {
            Cfg c{};
            q >> c[0] >> c[1] >> c[2];
            Expect(q, "robot " + std::to_string(i) + " x y theta", qf);
            scene.starts.push_back(c);
        }
        kw.clear();
        q >> kw;
        if(kw == "Goals")
        {
            int ng = 0;
            q >> ng;
            Expect(q, "Goals n", qf);
            for(int i = 0; i < ng; ++i)
            {
                Disc g;
                q >> g.x >> g.y >> g.radius;
                Expect(q, "goal " + std::to_string(i) + " x y radius", qf);
                scene.goals.push_back(g);
            }
        }
        else
        {
            q.clear();
            q.seekg(body);
            scene.starts.clear();
            for(int i = 0; i < nr; ++i)
            {
                Cfg  c{};
                Disc g;
                q >> c[0] >> c[1] >> c[2] >> g.x >> g.y >> g.radius;
                Expect(q, "robot " + std::to_string(i) + " start x y theta and goal x y radius", qf);
                scene.starts.push_back(c);
                scene.goals.push_back(g);
            }
        }
        std::size_t n = std::min(scene.starts.size(), scene.goals.size());
        if(src.has_num_robots())
            n = std::min<std::size_t>(n, static_cast<std::size_t>(src.num_robots()));
        scene.starts.resize(n);
        scene.goals.resize(n);
        scene.name = src.scene_file();
        LOG(INFO) << "scene " << sf << ": " << scene.obstacles.size() << " obstacles, " << n << " robots";
        return scene;
    }

    Scene LoadFollowScene(const config::FollowScene& src, const PathResolver& paths)
    {
        Scene        scene;
        const int    dims = src.has_grid_dims() ? src.grid_dims() : 128;
        double       minx = src.has_grid_min() ? src.grid_min().x() : -40, miny = src.has_grid_min() ? src.grid_min().y() : -40;
        double       maxx = src.has_grid_max() ? src.grid_max().x() : 40, maxy = src.has_grid_max() ? src.grid_max().y() : 40;

        const std::string f  = paths.Resolve(src.obstacles_file());
        std::ifstream     in = Open(f);
        int               n  = 0;
        in >> n;
        Expect(in, "number of polygons", f);
        for(int i = 0; i < n; ++i)
            scene.obstacles.push_back(ReadPolygon(in, /*with_heights=*/false));
        // Grid = union of configured grid and obstacle bounds (+ 2 eps).
        constexpr double kEps = 2 * algo::kEpsilon;
        for(const auto& p : scene.obstacles)
        {
            const auto bb = p.BoundingBox();
            minx          = std::min(minx, bb.min[0] - kEps);
            miny          = std::min(miny, bb.min[1] - kEps);
            maxx          = std::max(maxx, bb.max[0] + kEps);
            maxy          = std::max(maxy, bb.max[1] + kEps);
        }
        scene.grid = geometry::Grid2(dims, dims, minx, miny, maxx, maxy);
        scene.AddOuterWalls(src.has_boundary_thickness() ? src.boundary_thickness() : 0.4);
        scene.starts.push_back({src.start().x(), src.start().y(), src.start_theta()});
        std::vector<algo::Disc> waypoints;
        for(const auto& w : src.waypoints())
            waypoints.push_back({w.x(), w.y(), w.radius()});
        if(!waypoints.empty())
        {
            scene.goals.push_back(waypoints.back());
            PaintTubes(waypoints, scene);
        }
        scene.name = src.obstacles_file();
        return scene;
    }
}
