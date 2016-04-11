#pragma once
// PDDL encoding of the TAMP discrete layer (domain SOKO) and decoding of
// classical plans back into Actions.

#include "le_planners/tamp/action.hpp"
#include "le_planners/tamp/classical_planner.hpp"
#include "le_planners/tamp/problem.hpp"

#include <string>
#include <map>
#include <vector>

namespace le_planners::tamp
{
    /// Ordered, so the PDDL problem lists costs in the same order on every
    /// standard library.
    using ActionCosts = std::map<Action, double>;

    class PddlEncoder
    {
    public:
        explicit PddlEncoder(const Problem& problem);

        /// Problem file for discrete state `ds` = {robot room, carried object, object rooms...}.
        [[nodiscard]] std::string Encode(const std::vector<int>& ds, const ActionCosts& costs) const;

        /// Classical plan ("move r0 r1 d0", ...) -> actions. Throws on unknown actions.
        [[nodiscard]] static ActionPlan Decode(const ClassicalPlan& plan);

        /// Initial action costs.
        [[nodiscard]] static ActionCosts InitialCosts(const Problem& problem);

    private:
        std::string prefix_;
        std::string postfix_;
        std::size_t num_rooms_   = 0;
        int         num_objects_ = 0;
    };
}
