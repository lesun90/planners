#pragma once
// Roadmap: a weighted region graph with per-goal shortest-path data.
//
// This is the discrete abstraction the research planners search over
// ([IROS14], [ICAPS17], [JAIR18]; docs/papers/README.md). It is a plain value type: fill `regions` from any source
// (a PRM, a triangulation, a grid, your own graph), give point location and
// in-region sampling as callables, then call ComputeGoalData().

#include "le_planners/algo/geometry2d.hpp"
#include "le_planners/algo/graph_search.hpp"
#include "le_planners/algo/random.hpp"
#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <vector>

namespace le_planners::algo
{
    struct RoadmapRegion
    {
        Point2              center{};       // representative point
        bool                valid = true;
        std::vector<int>    neighbors;
        std::vector<double> dists;          // Euclidean length of each edge
        std::vector<double> weights;        // search cost of each edge (may include clearance)
        // filled by ComputeGoalData()
        std::vector<double>           dist_to_goal;  // per goal index
        std::vector<std::vector<int>> path_to_goal;  // per goal index: this region -> ... -> goal region
    };

    class Roadmap
    {
    public:
        std::vector<RoadmapRegion> regions;

        /// Point location: region containing p, or kNone. Must be set by the builder.
        std::function<int(const Point2&)> locate;
        /// Sample a point inside region `rid` (dtol is a radius hint used by point-like regions).
        std::function<Point2(int rid, double dtol, Rng& rng)> sample_in_region;

        /// Minimum clearance between parallel edges.
        double min_clearance = 4;

        [[nodiscard]] int NumRegions() const { return static_cast<int>(regions.size()); }
        [[nodiscard]] int Locate(const Point2& p) const { return locate ? locate(p) : kNone; }

        // ----- goal data ----------------------------------------------------
        [[nodiscard]] int NumGoals() const { return static_cast<int>(goal_regions_.size()); }
        [[nodiscard]] int GoalRegion(const int gid) const { return goal_regions_[static_cast<std::size_t>(gid)]; }
        [[nodiscard]] const std::vector<int>& GoalRegions() const { return goal_regions_; }
        /// Goal index whose goal region is `rid`, or kNone.
        [[nodiscard]] int GoalIndexOfRegion(const int rid) const
        {
            const auto it = region_to_goal_.find(rid);
            return it == region_to_goal_.end() ? kNone : it->second;
        }
        [[nodiscard]] double MinDistToGoal(const int gid) const { return min_dist_to_goal_[static_cast<std::size_t>(gid)]; }
        [[nodiscard]] double MaxDistToGoal(const int gid) const { return max_dist_to_goal_[static_cast<std::size_t>(gid)]; }
        [[nodiscard]] double DistToGoal(const int rid, const int gid) const
        {
            return regions[static_cast<std::size_t>(rid)].dist_to_goal[static_cast<std::size_t>(gid)];
        }
        [[nodiscard]] const std::vector<int>& PathToGoal(const int rid, const int gid) const
        {
            return regions[static_cast<std::size_t>(rid)].path_to_goal[static_cast<std::size_t>(gid)];
        }

        /// Run one Dijkstra per goal region over `weights` and store, for every
        /// region, its cost and path to each goal.
        void ComputeGoalData(const std::vector<int>& goal_regions)
        {
            goal_regions_ = goal_regions;
            region_to_goal_.clear();
            for(int g = 0; g < NumGoals(); ++g)
                region_to_goal_.emplace(goal_regions_[static_cast<std::size_t>(g)], g);  // first goal wins
            const std::size_t ng = goal_regions_.size();
            min_dist_to_goal_.assign(ng, kInfinity);
            max_dist_to_goal_.assign(ng, -kInfinity);
            for(auto& r : regions)
            {
                r.dist_to_goal.assign(ng, kInfinity);
                r.path_to_goal.assign(ng, {});
            }
            for(std::size_t g = 0; g < ng; ++g)
            {
                const auto graph = LambdaGraph<int, std::function<void(int, std::vector<std::pair<int, double>>&)>,
                                               std::function<bool(int)>, std::function<double(int)>>{
                    [this](const int u, std::vector<std::pair<int, double>>& out)
                    {
                        const auto& r = regions[static_cast<std::size_t>(u)];
                        for(std::size_t i = 0; i < r.neighbors.size(); ++i)
                            out.emplace_back(r.neighbors[i], r.weights[i]);
                    },
                    [](int) { return false; },
                    [](int) { return 0.0; }};
                const auto tree = AStar<int>(goal_regions_[g], graph);
                for(int i = 0; i < NumRegions(); ++i)
                {
                    auto& r          = regions[static_cast<std::size_t>(i)];
                    const double d   = tree.CostTo(i);
                    r.dist_to_goal[g] = d;
                    r.path_to_goal[g] = tree.ReversePathTo(i);
                    if(!r.path_to_goal[g].empty())
                    {
                        min_dist_to_goal_[g] = std::min(min_dist_to_goal_[g], d);
                        max_dist_to_goal_[g] = std::max(max_dist_to_goal_[g], d);
                    }
                }
            }
        }

        // ----- geometry helpers used by the multi-agent searches ----------
        [[nodiscard]] double RegionDistance(const int a, const int b) const
        {
            if(a == b)
                return 0;
            return PointDistance(regions[static_cast<std::size_t>(a)].center, regions[static_cast<std::size_t>(b)].center);
        }

        [[nodiscard]] double MinCostToNeighbors(const int k) const
        {
            double v = kInfinity;
            for(const double w : regions[static_cast<std::size_t>(k)].weights)
                v = std::min(v, w);
            return v;
        }

        /// True when robot A moving from->to and
        /// robot B moving check_from->check_to do not conflict.
        [[nodiscard]] bool EdgesCompatible(const int from, const int to, const int check_from, const int check_to) const
        {
            if(from == check_to && to == check_from)
                return false;  // swap
            if(to == check_to)
                return false;  // same target
            if(RegionDistance(from, check_from) < min_clearance)
                return !(RegionDistance(to, check_to) < min_clearance);
            const double cd = SegmentDistance(center(from), center(to), center(check_from), center(check_to));
            return !(cd < 5);  // fixed minimum edge clearance (docs/STATUS.md)
        }

    private:
        [[nodiscard]] const Point2& center(const int r) const { return regions[static_cast<std::size_t>(r)].center; }

        std::vector<int>    goal_regions_;
        std::map<int, int>  region_to_goal_;
        std::vector<double> min_dist_to_goal_;
        std::vector<double> max_dist_to_goal_;
    };
}
