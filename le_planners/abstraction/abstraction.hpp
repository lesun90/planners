#pragma once
// Builders of the discrete abstraction (algo::Roadmap) from a Scene.
//
//   "tri" - constrained Delaunay triangulation of free space
//   "prm" - roadmap seeded per triangle, connected by straight edges
//           (Algorithm 1 of [JAIR18]; docs/papers/README.md)

#include "le_planners/algo/roadmap.hpp"
#include "le_planners/core/config.hpp"
#include "le_planners/core/registry.hpp"
#include "le_planners/geometry/grid.hpp"
#include "le_planners/geometry/triangulation.hpp"
#include "le_planners/scene/scene.hpp"

#include <memory>
#include <vector>

namespace le_planners
{
    class Abstraction
    {
    public:
        virtual ~Abstraction() = default;
        /// Builds the roadmap (regions, edges, locate, sample_in_region). Goal
        /// data is computed separately with BuildRoadmapForScene().
        [[nodiscard]] virtual algo::Roadmap Build(const Scene& scene, algo::Rng& rng, algo::Metrics* metrics) = 0;
        [[nodiscard]] virtual std::string   TypeName() const = 0;
    };

    using AbstractionRegistry = Registry<Abstraction, const google::protobuf::Message&>;

    /// Builds the roadmap and its goal data for the scene's goals. Returns the
    /// goal region of each robot.
    algo::Roadmap BuildRoadmapForScene(Abstraction& abstraction, const Scene& scene, algo::Rng& rng,
                                       algo::Metrics* metrics, std::vector<int>* goal_regions = nullptr);

    /// Triangulated free space with a grid-accelerated point locator. Shared by
    /// the tri and prm abstractions and by the TAMP decomposition.
    struct TriDecomposition
    {
        struct Cell
        {
            int              inside = algo::kNone;
            std::vector<int> intersect;
        };
        std::vector<Polygon> triangles;
        std::vector<bool>    valid;
        std::vector<std::array<int, 3>> neighbors;
        geometry::Grid2      grid;
        std::vector<Cell>    cells;

        static TriDecomposition Build(const Scene& scene, const geometry::TriangulationOptions& opt, double min_valid_area);
        /// Registers polygon `id` (any shape) in the point locator.
        void AddToLocator(int id, const Polygon& poly);
        /// Polygon containing p among the registered ones, or kNone.
        [[nodiscard]] int Locate(const Point2& p, const std::vector<Polygon>& polys) const;
    };
}

#define LE_REGISTER_ABSTRACTION(Class, Options, name, description) \
    LE_REGISTER_IN(::le_planners::AbstractionRegistry, Class, Options, name, description)
