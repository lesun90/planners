#pragma once
// Penalised weighted group selection.
// Standard library only.

#include "le_planners/algo/types.hpp"

#include <concepts>
#include <map>

namespace le_planners::algo
{
    // Penalised group selection.
    //
    // The core selection rule of the follow, cooperative, coordinated and
    // E-planners: groups have weights, the heaviest group is selected, its
    // weight is multiplied by `penalty` (< 1), and when it drops below
    // `min_weight` every weight is divided by `penalty` (re-normalisation).
    template <typename Key, typename Group>
        requires requires(Group g) { { g.weight } -> std::convertible_to<double>; }
    class PenalizedSelector
    {
    public:
        PenalizedSelector(const double penalty, const double min_weight)
            : penalty_(penalty), min_weight_(min_weight)
        {
        }

        std::map<Key, Group>&       Groups() { return groups_; }
        const std::map<Key, Group>& Groups() const { return groups_; }

        /// Heaviest group (strictly greater wins, so the first key wins ties), or nullptr.
        [[nodiscard]] Group* SelectMax()
        {
            Group* best  = nullptr;
            double wbest = -kInfinity;
            for(auto& [k, g] : groups_)
                if(g.weight > wbest)
                {
                    wbest = g.weight;
                    best  = &g;
                }
            return best;
        }

        /// Applies the penalty to g and re-normalises if needed.
        void Penalize(Group& g)
        {
            g.weight *= penalty_;
            if(g.weight < min_weight_)
                for(auto& [k, other] : groups_)
                    other.weight /= penalty_;
        }

    private:
        double               penalty_;
        double               min_weight_;
        std::map<Key, Group> groups_;
    };
}
