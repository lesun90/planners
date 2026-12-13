// Cooperative A* as a registered multi-agent search.
#include "le_planners/algo/coop_astar.hpp"
#include "le_planners/planning/search.hpp"
#include "le_planners/proto/search.pb.h"

namespace le_planners
{
    class CoopAStarSearch : public MultiAgentSearch
    {
    public:
        explicit CoopAStarSearch(const google::protobuf::Message& options)
        {
            config::CoopAStarOptions d;
            d.set_depth(5);
            d.set_fallback_to_shortest_path(true);
            const auto o = ResolveOptions(options, d);
            opt_         = {.depth = o.depth(), .fallback_to_shortest_path = o.fallback_to_shortest_path()};
        }

        algo::MultiAgentSearchFn Bind(const algo::Roadmap& rm) const override
        {
            return [&rm, opt = opt_](const algo::MultiAgentQuery& q, algo::Rng& rng) { return algo::CoopAStar(rm, q, opt, rng); };
        }

    private:
        algo::CoopAStarOptions opt_;
    };
}

LE_REGISTER_SEARCH(le_planners::CoopAStarSearch, le_planners::config::CoopAStarOptions,
                   "coop_astar", "Windowed Cooperative A* (randomised priorities)")
