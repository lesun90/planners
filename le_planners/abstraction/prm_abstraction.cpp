// PRM abstraction seeded per triangle of the free space.
//
// Paper: [IROS14] Guiding Sampling-Based Tree Search for Motion Planning with Dynamics
// via Probabilistic Roadmap Abstractions, IROS 2014 (docs/papers/le2014.pdf)
// and Algorithm 1 of [JAIR18] Cooperative, Dynamics-Based, and Abstraction-Guided Multi-robot Motion
// Planning, JAIR 63, 2018 (docs/papers/PaperJAIR18.pdf)
//
// 1. A coarse triangulation (max area 25) gives "seed regions".
// 2. Goal and start configurations become roadmap nodes; then a BFS over the
//    triangles, starting from the goals' and starts' triangles, adds one
//    collision-free sample per triangle and connects k nearest neighbours by
//    straight, line-of-sight edges of length in [min_edge, max_edge].
// 3. While some robot's start and goal are disconnected (and the time budget
//    allows), the minimum edge length is relaxed and more samples are added.
#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/algo/disjoint_set.hpp"
#include "le_planners/algo/nearest_neighbors.hpp"
#include "le_planners/proto/abstraction.pb.h"
#include "le_planners/robots/car.hpp"

#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <queue>
#include <set>

namespace le_planners
{
    namespace
    {
        config::PrmAbstractionOptions Defaults()
        {
            config::PrmAbstractionOptions o;
            o.set_num_neighbors(10);
            o.set_min_edge(5);
            o.set_max_edge(8);
            o.set_seed_triangle_area(25);
            o.set_max_repair_rounds(1000);  // max_seconds: unset (no wall-clock cap)
            return o;
        }
    }

    class PrmAbstraction : public Abstraction
    {
    public:
        explicit PrmAbstraction(const google::protobuf::Message& options)
            : opt_(ResolveOptions(options, Defaults())),
              nn_options_{.backend = opt_.nearest_neighbors() == config::NN_LINEAR ? algo::NnBackend::kLinear
                                                                                  : algo::NnBackend::kGnat}
        {
        }

        std::string TypeName() const override { return "prm"; }

        algo::Roadmap Build(const Scene& scene, algo::Rng& rng, algo::Metrics*) override
        {
            // Samples are validated with the default car, whatever robot model the
            // planner uses: the roadmap is a relaxed, robot-independent abstraction.
            CarVehicle car(scene, CarParams{});
            car_     = &car;
            scene_   = &scene;
            rm_      = algo::Roadmap{};
            rm_.min_clearance = 4;
            cfgs_.clear();
            attempts_.clear();
            dset_    = algo::DisjointSet{};
            nn_      = algo::NearestNeighbors(nn_options_);
            connect_ = 0;
            min_connect_ = opt_.min_edge();
            max_connect_ = opt_.max_edge();

            tri_ = TriDecomposition::Build(scene, {true, 20, opt_.seed_triangle_area()}, 2.5);
            has_sample_.assign(tri_.triangles.size(), false);
            visited_.assign(tri_.triangles.size(), false);

            GenerateSamples(rng);

            // Connectivity repair. Bounded by rounds, not time, so the roadmap is
            // reproducible.
            const auto start   = std::chrono::steady_clock::now();
            auto       elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(); };
            int        rounds  = 0;
            bool       timed_out = false;
            while(!AllConnected() && rounds < opt_.max_repair_rounds())
            {
                if(opt_.has_max_seconds() && elapsed() >= opt_.max_seconds())
                {
                    timed_out = true;
                    break;
                }
                ++rounds;
                min_connect_ *= 0.8;
                if(min_connect_ < opt_.min_edge() * 0.5)
                    min_connect_ = opt_.min_edge();
                for(int i = 0; i < static_cast<int>(tri_.triangles.size()); ++i)
                    if(!has_sample_[static_cast<std::size_t>(i)])
                    {
                        SampleInTriangle(i, rng);
                        ConnectNew(10);
                    }
                if(!AllConnected())
                {
                    RandomSample(rng);
                    ConnectNew(10);
                }
            }
            if(timed_out)
                LOG(WARNING) << "prm: connectivity repair stopped by max_seconds after " << rounds
                             << " rounds; the roadmap depends on machine speed. For a reproducible roadmap set "
                                "max_repair_rounds: "
                             << rounds << " and leave max_seconds unset";
            if(!AllConnected())
                LOG(WARNING) << "prm: some start/goal pairs are still disconnected after " << rounds << " repair rounds";

            // Point location: nearest node (2-D). Sampling: disc of radius dtol.
            auto centers = std::make_shared<std::vector<Point2>>();
            for(const auto& r : rm_.regions)
                centers->push_back(r.center);
            rm_.locate = [centers](const Point2& p)
            {
                int    best  = algo::kNone;
                double dbest = algo::kInfinity;
                for(int i = 0; i < static_cast<int>(centers->size()); ++i)
                {
                    const double d = algo::PointDistance(p, (*centers)[static_cast<std::size_t>(i)]);
                    if(d < dbest)
                    {
                        dbest = d;
                        best  = i;
                    }
                }
                return best;
            };
            rm_.sample_in_region = [centers](const int rid, const double dtol, algo::Rng& r)
            {
                const auto& c = (*centers)[static_cast<std::size_t>(rid)];
                return algo::SamplePointInCircle(r, c[0], c[1], dtol);
            };
            car_   = nullptr;
            return std::move(rm_);
        }

    private:
        int AddNode(const Cfg& c)
        {
            algo::RoadmapRegion r;
            r.center = algo::XY(c);
            rm_.regions.push_back(std::move(r));
            cfgs_.push_back(c);
            attempts_.emplace_back();
            dset_.Make();
            const int id = rm_.NumRegions() - 1;
            nn_.Add(id, [this](const int a, const int b) { return algo::PointDistance(Center(a), Center(b)); });
            return id;
        }

        [[nodiscard]] int Nearest(const Point2& p) const
        {
            int    best  = algo::kNone;
            double dbest = algo::kInfinity;
            for(int i = 0; i < rm_.NumRegions(); ++i)
            {
                const double d = algo::PointDistance(p, rm_.regions[static_cast<std::size_t>(i)].center);
                if(d < dbest)
                {
                    dbest = d;
                    best  = i;
                }
            }
            return best;
        }

        void PushNeighbors(const int t, std::queue<int>& q) const
        {
            for(const int k : tri_.neighbors[static_cast<std::size_t>(t)])
                if(k >= 0 && !visited_[static_cast<std::size_t>(k)])
                    q.push(k);
        }

        void GenerateSamples(algo::Rng& rng)
        {
            std::queue<int>  q;
            std::vector<int> seeded;
            min_connect_ = 0.5;
            const std::size_t n = scene_->NumRobots();
            starts_.assign(n, algo::kNone);
            goals_.assign(n, algo::kNone);
            for(std::size_t r = 0; r < n; ++r)
            {
                const Disc& g = scene_->goals[r];
                int         t = tri_.Locate(g.Center(), tri_.triangles);
                seeded.push_back(t);
                goals_[r] = AddNode({g.x, g.y, g.radius});  // the goal disc stored as a cfg
                if(t >= 0)  // goals outside the triangulation have no seed triangle
                {
                    visited_[static_cast<std::size_t>(t)] = true;
                    PushNeighbors(t, q);
                }
                ConnectNew(opt_.num_neighbors());

                const Cfg& s = scene_->starts[r];
                t            = tri_.Locate(algo::XY(s), tri_.triangles);
                if(std::find(seeded.begin(), seeded.end(), t) != seeded.end())
                    continue;  // one node per seed triangle
                seeded.push_back(t);
                starts_[r] = AddNode(s);
                if(t >= 0)
                {
                    visited_[static_cast<std::size_t>(t)] = true;
                    PushNeighbors(t, q);
                }
                ConnectNew(opt_.num_neighbors());
            }
            min_connect_ = opt_.min_edge();

            while(!q.empty())
            {
                const int u = q.front();
                q.pop();
                if(visited_[static_cast<std::size_t>(u)])
                    continue;
                SampleInTriangle(u, rng);
                ConnectNew(opt_.num_neighbors());
                visited_[static_cast<std::size_t>(u)] = true;
                PushNeighbors(u, q);
            }
            for(int i = 0; i < static_cast<int>(tri_.triangles.size()); ++i)
                if(!has_sample_[static_cast<std::size_t>(i)])
                {
                    SampleInTriangle(i, rng);
                    ConnectNew(opt_.num_neighbors());
                }
        }

        /// Up to 10-20 tries for a valid sample
        /// at the right distance from the roadmap.
        void SampleInTriangle(const int t, algo::Rng& rng)
        {
            if(!tri_.valid[static_cast<std::size_t>(t)])
                return;
            const long tries = algo::UniformInt(rng, 10, 20);
            for(long i = 0; i < tries; ++i)
            {
                Cfg          c = car_->SampleCfg(rng);
                const Point2 p = tri_.triangles[static_cast<std::size_t>(t)].SampleInside(rng);
                c[0]           = p[0];
                c[1]           = p[1];
                if(!car_->IsCfgValid(c))
                    continue;
                const int    nn   = Nearest(p);
                const double d    = nn >= 0 ? algo::PointDistance(p, rm_.regions[static_cast<std::size_t>(nn)].center) : max_connect_ / 2;
                const double dobs = car_->ClearanceAt(c);
                if(d > min_connect_ && d < max_connect_ && dobs > 0.5)
                {
                    AddNode(c);
                    has_sample_[static_cast<std::size_t>(t)] = true;
                    return;
                }
            }
        }

        /// Adds one valid sample anywhere in the free space.
        void RandomSample(algo::Rng& rng)
        {
            const Cfg c  = car_->SampleCfg(rng);
            int       nn = algo::kNone;
            double    d  = algo::kInfinity;
            for(int i = 0; i < static_cast<int>(cfgs_.size()); ++i)
            {
                const double di = algo::PointDistance(algo::XY(c), rm_.regions[static_cast<std::size_t>(i)].center);
                if(di < d)
                {
                    d  = di;
                    nn = i;
                }
            }
            const double d3 = nn >= 0 ? car_->DistanceCfg(c, cfgs_[static_cast<std::size_t>(nn)]) : algo::kInfinity;
            if(d3 >= min_connect_ && car_->ClearanceAt(c) > 0.5)
                AddNode(c);
        }

        [[nodiscard]] const Point2& Center(const int i) const { return rm_.regions[static_cast<std::size_t>(i)].center; }

        /// Connect every node added since the last call to
        /// its k nearest neighbours. The index holds every node (AddNode adds to
        /// it), as in the original: rebuilding it on each call made the build
        /// quadratic in the number of nodes.
        void ConnectNew(const int k)
        {
            for(; connect_ < rm_.NumRegions(); ++connect_)
            {
                const Point2 p    = Center(connect_);
                const auto   near = nn_.KNearest([&](const int j) { return algo::PointDistance(p, Center(j)); },
                                                 static_cast<std::size_t>(k), connect_);
                for(const int j : near)
                    TryEdge(connect_, j);
            }
        }

        void TryEdge(const int a, const int b)
        {
            auto& ra = rm_.regions[static_cast<std::size_t>(a)];
            auto& rb = rm_.regions[static_cast<std::size_t>(b)];
            if(scene_->SegmentBlocked(ra.center, rb.center))
                return;
            if(attempts_[static_cast<std::size_t>(a)].contains(b))
                return;
            attempts_[static_cast<std::size_t>(a)].insert(b);
            attempts_[static_cast<std::size_t>(b)].insert(a);
            const double d = algo::PointDistance(ra.center, rb.center);
            if(d > max_connect_ || d < min_connect_)
                return;
            ra.neighbors.push_back(b);
            ra.dists.push_back(d);
            ra.weights.push_back(d);
            rb.neighbors.push_back(a);
            rb.dists.push_back(d);
            rb.weights.push_back(d);
            rm_.min_clearance = std::min(rm_.min_clearance, d);
            dset_.Join(a, b);
        }

        bool AllConnected()
        {
            for(std::size_t r = 0; r < starts_.size(); ++r)
            {
                const int s = starts_[r] >= 0 ? starts_[r] : Nearest(algo::XY(scene_->starts[r]));
                const int g = goals_[r];
                if(s < 0 || g < 0 || !dset_.Same(s, g))
                    return false;
            }
            return true;
        }

        config::PrmAbstractionOptions opt_;
        algo::NearestNeighborsOptions nn_options_;
        const Scene*                  scene_ = nullptr;
        const CarVehicle*             car_   = nullptr;
        TriDecomposition              tri_;
        algo::Roadmap                 rm_;
        std::vector<Cfg>              cfgs_;
        std::vector<std::set<int>>    attempts_;
        algo::DisjointSet             dset_;
        algo::NearestNeighbors        nn_;
        std::vector<bool>             has_sample_, visited_;
        std::vector<int>              starts_, goals_;
        int                           connect_     = 0;
        double                        min_connect_ = 5;
        double                        max_connect_ = 8;
    };
}

LE_REGISTER_ABSTRACTION(le_planners::PrmAbstraction, le_planners::config::PrmAbstractionOptions,
                        "prm", "PRM seeded per triangle")
