#pragma once
// Discrete actions of the task-and-motion domain and action plans.

#include "le_planners/algo/types.hpp"

#include <compare>

#include <functional>
#include <vector>

namespace le_planners::tamp
{
    enum class ActionType
    {
        kMove           = 0,
        kMoveWithObject = 1,
        kPickup         = 2,
        kRelease        = 3,
    };

    struct Action
    {
        ActionType type      = ActionType::kMove;
        int        from_room = algo::kNone;
        int        to_room   = algo::kNone;
        int        door      = algo::kNone;
        int        object    = algo::kNone;
        bool operator==(const Action&) const  = default;
        auto operator<=>(const Action&) const = default;  // ordered: PDDL output is deterministic
    };

    struct ActionHash
    {
        std::size_t operator()(const Action& a) const noexcept
        {
            std::size_t h = static_cast<std::size_t>(a.type);
            for(const int x : {a.from_room, a.to_room, a.door, a.object})
                h = h * 1000003u ^ std::hash<int>{}(x);
            return h;
        }
    };

    struct ActionPlan
    {
        std::vector<Action> actions;
        double              cost = algo::kInfinity;
    };
}
