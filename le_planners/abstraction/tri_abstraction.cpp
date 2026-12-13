// Triangulation abstraction.
#include "le_planners/abstraction/abstraction.hpp"
#include "le_planners/proto/abstraction.pb.h"

#include <cmath>
#include <memory>

namespace le_planners
{
    namespace
    {
        config::TriAbstractionOptions Defaults()
        {
            config::TriAbstractionOptions o;
            o.set_conforming_delaunay(true);
            o.set_min_angle_deg(20);
            o.set_max_area(100);
            o.set_min_valid_area(2.5);
            o.set_clearance_exponent(5);
            return o;
        }
    }

    class TriAbstraction : public Abstraction
    {
    public:
        explicit TriAbstraction(const google::protobuf::Message& options) : opt_(ResolveOptions(options, Defaults())) {}

        algo::Roadmap Build(const Scene& scene, algo::Rng&, algo::Metrics*) override
        {
            auto d = std::make_shared<TriDecomposition>(TriDecomposition::Build(
                scene, {opt_.conforming_delaunay(), opt_.min_angle_deg(), opt_.max_area()}, opt_.min_valid_area()));

            algo::Roadmap rm;
            const int     n = static_cast<int>(d->triangles.size());
            rm.regions.resize(static_cast<std::size_t>(n));
            for(int i = 0; i < n; ++i)
            {
                auto& r  = rm.regions[static_cast<std::size_t>(i)];
                r.center = d->triangles[static_cast<std::size_t>(i)].SomePointInside();
                r.valid  = d->valid[static_cast<std::size_t>(i)];
            }
            for(int i = 0; i < n; ++i)
            {
                auto& r = rm.regions[static_cast<std::size_t>(i)];
                if(!r.valid)
                    continue;
                for(const int k : d->neighbors[static_cast<std::size_t>(i)])
                    if(k >= 0 && rm.regions[static_cast<std::size_t>(k)].valid)
                    {
                        const double dist = algo::PointDistance(r.center, rm.regions[static_cast<std::size_t>(k)].center);
                        r.neighbors.push_back(k);
                        r.dists.push_back(dist);
                        r.weights.push_back(dist);
                    }
            }
            UpdateClearance(scene, rm);

            rm.locate = [d](const Point2& p) { return d->Locate(p, d->triangles); };
            rm.sample_in_region = [d](const int rid, double, algo::Rng& rng)
            { return d->triangles[static_cast<std::size_t>(rid)].SampleInside(rng); };
            return rm;
        }

        std::string TypeName() const override { return "tri"; }

    private:
        /// Edge weight = length / clearance^exponent.
        void UpdateClearance(const Scene& scene, algo::Roadmap& rm) const
        {
            for(auto& r : rm.regions)
            {
                if(!r.valid)
                    continue;
                for(std::size_t j = 0; j < r.neighbors.size(); ++j)
                {
                    const auto& e = rm.regions[static_cast<std::size_t>(r.neighbors[j])];
                    if(!e.valid)
                        continue;
                    const double d = scene.Distance(Polygon({r.center, e.center}));
                    double       w = r.dists[j] / std::pow(d, opt_.clearance_exponent());
                    if(w < algo::kEpsilon)
                        w = algo::kEpsilon;
                    r.weights[j] = w;
                }
            }
        }

        config::TriAbstractionOptions opt_;
    };
}

LE_REGISTER_ABSTRACTION(le_planners::TriAbstraction, le_planners::config::TriAbstractionOptions,
                        "tri", "Constrained Delaunay triangulation of free space")
