#include "le_planners/tamp/problem.hpp"

#include "le_planners/core/config.hpp"
#include "le_planners/io/loaders.hpp"

#include <cmath>
#include <fstream>

namespace le_planners::tamp
{
    Scene Problem::MakeScene() const
    {
        Scene s;
        s.grid      = geometry::Grid2(128, 128, grid.Min()[0], grid.Min()[1], grid.Max()[0], grid.Max()[1]);
        s.obstacles = obstacles;
        s.AddBoundaryWalls(grid.Min()[0], grid.Min()[1], grid.Max()[0], grid.Max()[1], 1.0);
        s.starts.push_back(robot_init);
        s.name = "tamp";
        return s;
    }

    Problem LoadProblem(const std::string& path)
    {
        std::ifstream in(path);
        if(!in)
            throw ConfigError("cannot open " + path);
        auto expect = [&](const char* what)
        {
            if(!in)
                throw ConfigError(path + ": expecting " + what);
        };
        Problem     p;
        std::string kw;
        double      minx = 0, miny = 0, maxx = 0, maxy = 0;
        int         dx = 0, dy = 0;
        in >> kw >> minx >> miny >> maxx >> maxy >> dx >> dy;
        expect("Grid2 minx miny maxx maxy dimx dimy");
        p.grid = geometry::Grid2(dx, dy, minx, miny, maxx, maxy);
        in >> kw >> p.robot_init[0] >> p.robot_init[1] >> p.robot_init[2];
        expect("RobotInitCfg x y theta");

        int nrooms = 0;
        in >> kw >> nrooms;
        expect("Rooms n");
        for(int i = 0; i < nrooms; ++i)
        {
            Room r;
            int  nd = 0;
            in >> nd;
            r.doors.resize(static_cast<std::size_t>(nd));
            for(auto& d : r.doors)
                in >> d;
            in >> r.depot[0] >> r.depot[1] >> r.depot[2] >> r.depot[3];
            expect("room doors and depot");
            const auto cell = p.grid.CellFromId(i);
            r.box           = {cell.min[0], cell.min[1], cell.max[0], cell.max[1]};
            p.rooms.push_back(r);
        }
        int ndoors = 0;
        in >> kw >> ndoors;
        expect("Doors n");
        for(int i = 0; i < ndoors; ++i)
        {
            Door d;
            in >> d.room1 >> d.room2 >> d.box[0] >> d.box[1] >> d.box[2] >> d.box[3];
            expect("door room1 room2 box");
            p.doors.push_back(d);
        }
        int nobjs = 0;
        in >> kw >> nobjs;
        expect("Objects n");
        for(int i = 0; i < nobjs; ++i)
        {
            Object o;
            in >> o.goal_room >> o.cfg[0] >> o.cfg[1] >> o.cfg[2];
            expect("object goal room and pose");
            o.shape = io::ReadPolygon(in, /*with_heights=*/true);
            p.objects.push_back(std::move(o));
        }
        int nobs = 0;
        in >> kw >> nobs;
        expect("Obstacles n");
        for(int i = 0; i < nobs; ++i)
            p.obstacles.push_back(io::ReadPolygon(in, /*with_heights=*/true));
        return p;
    }

    Cfg Compose(const Cfg& a, const Cfg& b)
    {
        const double c = std::cos(a[2]), s = std::sin(a[2]);
        return {a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]};
    }

    Cfg Inverse(const Cfg& a)
    {
        const double c = std::cos(a[2]), s = std::sin(a[2]);
        return {-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]};
    }

    Point2 Apply(const Cfg& a, const Point2& p)
    {
        const double c = std::cos(a[2]), s = std::sin(a[2]);
        return {a[0] + c * p[0] - s * p[1], a[1] + s * p[0] + c * p[1]};
    }
}
