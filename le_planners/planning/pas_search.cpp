// Push and Swap (Luna & Bekris) as a registered multi-agent search.
#include "third_party/pas/PushAndSwap.hpp"
#include "le_planners/algo/multi_agent.hpp"
#include "le_planners/planning/search.hpp"
#include "le_planners/proto/search.pb.h"

#include <glog/logging.h>

#include <algorithm>
#include <array>
#include <tuple>
#include <vector>

namespace le_planners
{
    /// Push and Swap (Luna & Bekris, 2011) via the vendored implementation; one of
    /// the multi-agent searches evaluated in [JAIR18] (docs/papers/README.md).
    class PushAndSwapSearch : public MultiAgentSearch
    {
    public:
        explicit PushAndSwapSearch(const google::protobuf::Message& options)
        {
            (void)ResolveOptions(options, config::PushAndSwapOptions{});
        }
        algo::MultiAgentSearchFn Bind(const algo::Roadmap& rm) const override
        {
            return [&rm](const algo::MultiAgentQuery& q, algo::Rng&) { return Run(rm, q); };
        }

    private:
        static algo::MultiAgentPaths Run(const algo::Roadmap& rm, const algo::MultiAgentQuery& q)
        {
            std::vector<std::array<double, 2>>                          positions;
            std::vector<std::tuple<unsigned int, unsigned int, double>> edges;
            for(int i = 0; i < rm.NumRegions(); ++i)
            {
                const auto& r = rm.regions[static_cast<std::size_t>(i)];
                positions.push_back({r.center[0], r.center[1]});
                for(std::size_t k = 0; k < r.neighbors.size(); ++k)
                    edges.emplace_back(static_cast<unsigned>(i), static_cast<unsigned>(r.neighbors[k]), r.weights[k]);
            }
            PaS::Graph graph;
            graph.setupFromEdges(positions, edges);
            std::vector<PaS::Agent> agents;
            for(std::size_t i = 0; i < q.inits.size(); ++i)
                agents.emplace_back(static_cast<unsigned>(i), static_cast<unsigned>(q.inits[i]),
                                    static_cast<unsigned>(q.goals[i]));
            PaS::PushAndSwap      pas(agents, &graph);
            algo::MultiAgentPaths paths(q.inits.size());
            if(!pas.solve())
            {
                VLOG(1) << "push-and-swap: no solution";
                return paths;
            }
            // Replay the smoothed plan, padding robots that wait.
            const auto plan = PaS::PushAndSwap::smooth(pas.getPlan());
            for(std::size_t k = 0; k < q.inits.size(); ++k)
                paths[k].push_back(q.inits[k]);
            int maxsize = -1;
            for(const auto& step : plan)
            {
                auto& p = paths[static_cast<std::size_t>(step.first)];
                for(std::size_t j = 1; j < step.second.size(); ++j)
                    p.push_back(static_cast<int>(step.second[j]));
                for(const auto& other : paths)
                    maxsize = std::max(maxsize, static_cast<int>(other.size()));
                p.resize(static_cast<std::size_t>(maxsize), p.back());
            }
            return paths;
        }
    };
}

LE_REGISTER_SEARCH(le_planners::PushAndSwapSearch, le_planners::config::PushAndSwapOptions,
                   "pas", "Push and Swap (Luna & Bekris 2011)")
