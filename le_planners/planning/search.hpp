#pragma once
// Registry of discrete multi-agent searches. A search turns into a plain
// algo::MultiAgentSearchFn over a given roadmap.

#include "le_planners/algo/roadmap.hpp"
#include "le_planners/algo/team.hpp"
#include "le_planners/core/config.hpp"
#include "le_planners/core/registry.hpp"

namespace le_planners
{
    class MultiAgentSearch
    {
    public:
        virtual ~MultiAgentSearch() = default;
        /// Search over `roadmap` (which must outlive the returned function).
        [[nodiscard]] virtual algo::MultiAgentSearchFn Bind(const algo::Roadmap& roadmap) const = 0;
    };

    using SearchRegistry = Registry<MultiAgentSearch, const google::protobuf::Message&>;
}

#define LE_REGISTER_SEARCH(Class, Options, name, description) \
    LE_REGISTER_IN(::le_planners::SearchRegistry, Class, Options, name, description)
