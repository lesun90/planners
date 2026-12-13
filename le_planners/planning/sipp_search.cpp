// SIPP as a registered multi-agent search.
#include "le_planners/algo/sipp.hpp"
#include "le_planners/planning/search.hpp"
#include "le_planners/proto/search.pb.h"

#include <glog/logging.h>

#include <algorithm>
#include <array>
#include <tuple>
#include <vector>

namespace le_planners
{
    class SippSearch : public MultiAgentSearch
    {
    public:
        explicit SippSearch(const google::protobuf::Message& options) { (void)ResolveOptions(options, config::SippOptions{}); }
        algo::MultiAgentSearchFn Bind(const algo::Roadmap& rm) const override
        {
            return [&rm](const algo::MultiAgentQuery& q, algo::Rng& rng) { return algo::Sipp(rm, q, rng); };
        }
    };
}

LE_REGISTER_SEARCH(le_planners::SippSearch, le_planners::config::SippOptions,
                   "sipp", "Safe Interval Path Planning (prioritised)")
