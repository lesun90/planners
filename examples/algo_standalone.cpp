// Standalone use of the le_planners algorithm library: no scene, no simulator, no
// registry, no Rerun. Only //le_planners/algo (header-only: the standard library
// and glog; the RRT logs every iteration with LOG(INFO)).
//
//   bazel run //examples:algo_standalone
//
// 1. A* on a 10x10 grid with a wall.
// 2. A kinodynamic RRT for a toy point robot (implements the Vehicle concept).
// 3. Cooperative A* for two agents swapping sides on a small roadmap.

#include "le_planners/algo/algo.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

namespace
{
    using namespace le_planners::algo;

    // ---------------------------------------------------------------- 1. A*
    struct Grid
    {
        int w = 10, h = 10;
        int goal = 99;
        [[nodiscard]] bool Blocked(const int c) const { return c % w == 5 && c / w < 8; }  // wall with a gap
        void OutEdges(const int u, std::vector<std::pair<int, double>>& out) const
        {
            const int x = u % w, y = u / w;
            const int dx[] = {1, -1, 0, 0}, dy[] = {0, 0, 1, -1};
            for(int k = 0; k < 4; ++k)
            {
                const int nx = x + dx[k], ny = y + dy[k];
                if(nx < 0 || ny < 0 || nx >= w || ny >= h)
                    continue;
                const int v = ny * w + nx;
                if(!Blocked(v))
                    out.emplace_back(v, 1.0);
            }
        }
        [[nodiscard]] bool   IsGoal(const int u) const { return u == goal; }
        [[nodiscard]] double Heuristic(const int u) const
        {
            return std::abs(u % w - goal % w) + std::abs(u / w - goal / w);
        }
    };

    // ------------------------------------------------- 2. toy point robot
    // Holonomic point moving at constant speed toward a target; obstacles: a disc.
    class PointRobot
    {
    public:
        [[nodiscard]] State  GetState() const { return {x_, y_}; }
        void                 SetState(const State& s) { x_ = s[0]; y_ = s[1]; }
        void                 SetStateFromCfg(const Cfg& c) { x_ = c[0]; y_ = c[1]; }
        [[nodiscard]] Cfg    GetCfg() const { return {x_, y_, 0}; }
        [[nodiscard]] double GetSpeed() const { return 1; }
        void StartSteerToPosition(Rng&) {}
        void StartSteerToStop(Rng&) {}
        void SteerToPosition(const Point2& t, Rng&) { tx_ = t[0]; ty_ = t[1]; }
        void SteerToStop(const Point2& t, Rng& r) { SteerToPosition(t, r); }
        void SampleControl(Rng& r) { tx_ = UniformReal(r, 0, 10); ty_ = UniformReal(r, 0, 10); }
        void SimulateOneStep(Rng&)
        {
            const double dx = tx_ - x_, dy = ty_ - y_, d = std::hypot(dx, dy);
            if(d > 1e-9)
            {
                const double s = std::min(0.2, d) / d;
                x_ += dx * s;
                y_ += dy * s;
            }
        }
        [[nodiscard]] bool IsStateValid() const
        {
            return x_ >= 0 && y_ >= 0 && x_ <= 10 && y_ <= 10 && std::hypot(x_ - 5, y_ - 5) > 2;
        }
        [[nodiscard]] Cfg    SampleCfg(Rng& r) const { return {UniformReal(r, 0, 10), UniformReal(r, 0, 10), 0}; }
        [[nodiscard]] double DistanceCfg(const Cfg& a, const Cfg& b) const { return std::hypot(a[0] - b[0], a[1] - b[1]); }

    private:
        double x_ = 1, y_ = 1, tx_ = 1, ty_ = 1;
    };
    static_assert(Vehicle<PointRobot>);
}

int main()
{
    Rng rng(42);

    // 1. A*
    Grid grid;
    const auto tree = AStar<int>(0, grid);
    std::cout << "A*: found=" << tree.found << " cost=" << tree.CostTo(grid.goal)
              << " path length=" << tree.PathTo(grid.goal).size() << "\n";

    // 2. RRT
    PointRobot robot;
    Rrt<PointRobot> rrt(robot, Disc{9, 9, 0.5}, RrtOptions{.extend = {.min_steps = 5, .max_steps = 20}});
    const auto status = rrt.Run(Termination{.max_iterations = 5000}, rng);
    std::cout << "RRT: solved=" << (status == PlanStatus::kSolved) << " vertices=" << rrt.GetTree().Size()
              << " path length=" << rrt.Solution().Length() << "\n";

    // 3. Cooperative A* on a 5-region corridor with a side pocket:  0 - 1 - 2 - 3 - 4
    //                                                                       |
    //                                                                       5
    Roadmap rm;
    rm.min_clearance = 0.5;
    const std::vector<Point2> centers{{0, 0}, {10, 0}, {20, 0}, {30, 0}, {40, 0}, {20, 10}};
    const std::vector<std::pair<int, int>> edges{{0, 1}, {1, 2}, {2, 3}, {3, 4}, {2, 5}};
    for(const auto& c : centers)
        rm.regions.push_back({.center = c});
    for(const auto& [a, b] : edges)
    {
        const double d = PointDistance(centers[static_cast<std::size_t>(a)], centers[static_cast<std::size_t>(b)]);
        rm.regions[static_cast<std::size_t>(a)].neighbors.push_back(b);
        rm.regions[static_cast<std::size_t>(a)].dists.push_back(d);
        rm.regions[static_cast<std::size_t>(a)].weights.push_back(d);
        rm.regions[static_cast<std::size_t>(b)].neighbors.push_back(a);
        rm.regions[static_cast<std::size_t>(b)].dists.push_back(d);
        rm.regions[static_cast<std::size_t>(b)].weights.push_back(d);
    }
    const MultiAgentQuery q{.inits = {0, 4}, .goals = {4, 0}};
    rm.ComputeGoalData(q.goals);
    const auto paths = CoopAStar(rm, q, CoopAStarOptions{.depth = 12}, rng);
    std::cout << "Coop A*: solved=" << IsSolved(paths, q) << "\n";
    for(std::size_t r = 0; r < paths.size(); ++r)
    {
        std::cout << "  agent " << r << ":";
        for(const int v : paths[r])
            std::cout << ' ' << v;
        std::cout << "\n";
    }
    return 0;
}
