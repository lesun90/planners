#include "le_planners/tamp/pddl.hpp"

#include "le_planners/core/config.hpp"

#include <sstream>

namespace le_planners::tamp
{
    namespace
    {
        // Planner parameters
        constexpr int kCostMove           = 1;
        constexpr int kCostMoveWithObject = 4;
        constexpr int kCostPickup         = 2;
        constexpr int kCostRelease        = 3;

        int Id(const std::string& token)  // "r3" / "R3" / "o1" / "d0" -> 3 / 3 / 1 / 0
        {
            return std::stoi(token.substr(1));
        }
    }

    PddlEncoder::PddlEncoder(const Problem& problem)
        : num_rooms_(problem.rooms.size()), num_objects_(static_cast<int>(problem.objects.size()))
    {
        std::ostringstream pre;
        pre << "(define (problem SOKO-QUERY1) (:domain SOKO)\n (:objects\n";
        for(std::size_t i = 0; i < problem.rooms.size(); ++i)
            pre << "   R" << i << " - room\n";
        for(std::size_t i = 0; i < problem.doors.size(); ++i)
            pre << "   d" << i << " - door\n";
        for(int i = 0; i < num_objects_; ++i)
            pre << "   o" << i << " - movable\n";
        pre << ")\n(:init\n";
        for(std::size_t i = 0; i < problem.doors.size(); ++i)
        {
            const auto& d = problem.doors[i];
            pre << "   (connects R" << d.room1 << " R" << d.room2 << " d" << i << ") (connects R" << d.room2 << " R" << d.room1
                << " d" << i << ")\n";
        }
        prefix_ = pre.str();

        std::ostringstream post;
        post << "   (= (total-cost) 0)\n)\n(:goal (and (robotEmpty)\n";
        for(int i = 0; i < num_objects_; ++i)
            post << "  (objInRoom o" << i << " R" << problem.objects[static_cast<std::size_t>(i)].goal_room << ")\n";
        post << "))\n(:metric minimize (total-cost))\n)\n";
        postfix_ = post.str();
    }

    std::string PddlEncoder::Encode(const std::vector<int>& ds, const ActionCosts& costs) const
    {
        std::ostringstream m;
        m << prefix_ << "   (robotInRoom R" << ds[0] << ")\n";
        std::vector<bool> empty(num_rooms_, true);
        for(int i = 0; i < num_objects_; ++i)
        {
            const int room = ds[static_cast<std::size_t>(2 + i)];
            m << "   (objInRoom o" << i << " R" << room << ")\n";
            if(room >= 0 && room < static_cast<int>(empty.size()))
                empty[static_cast<std::size_t>(room)] = false;
        }
        for(std::size_t i = 0; i < empty.size(); ++i)
            if(empty[i])
                m << "   (empty R" << i << ")\n";
        if(ds[1] >= 0)
            m << "   (carry o" << ds[1] << ")\n";
        else
            m << "   (robotEmpty)\n";
        for(const auto& [a, cost] : costs)
        {
            const int c = static_cast<int>(cost);
            switch(a.type)
            {
            case ActionType::kMove:
                m << "   (= (moveCost R" << a.from_room << " R" << a.to_room << " d" << a.door << ") " << c << ")\n";
                break;
            case ActionType::kMoveWithObject:
                m << "   (= (moveWithObjectCost R" << a.from_room << " R" << a.to_room << " d" << a.door << " o" << a.object
                  << ") " << c << ")\n";
                break;
            case ActionType::kPickup:
                m << "   (= (pickupObjectCost R" << a.from_room << " o" << a.object << ") " << c << ")\n";
                break;
            case ActionType::kRelease:
                m << "   (= (releaseObjectCost R" << a.from_room << " o" << a.object << ") " << c << ")\n";
                break;
            }
        }
        m << postfix_;
        return m.str();
    }

    ActionPlan PddlEncoder::Decode(const ClassicalPlan& plan)
    {
        ActionPlan out;
        for(const auto& g : plan.actions)
        {
            Action a;
            if(g.name == "move" && g.args.size() == 3)
                a = {ActionType::kMove, Id(g.args[0]), Id(g.args[1]), Id(g.args[2]), algo::kNone};
            else if(g.name == "movewithobject" && g.args.size() == 4)
                a = {ActionType::kMoveWithObject, Id(g.args[0]), Id(g.args[1]), Id(g.args[2]), Id(g.args[3])};
            else if(g.name == "pickupobject" && g.args.size() == 2)
                a = {ActionType::kPickup, Id(g.args[0]), Id(g.args[0]), algo::kNone, Id(g.args[1])};
            else if(g.name == "releaseobject" && g.args.size() == 2)
                a = {ActionType::kRelease, Id(g.args[0]), Id(g.args[0]), algo::kNone, Id(g.args[1])};
            else
                throw ConfigError("unexpected action in plan: " + g.name);
            out.actions.push_back(a);
        }
        out.cost = plan.cost;
        return out;
    }

    ActionCosts PddlEncoder::InitialCosts(const Problem& problem)
    {
        ActionCosts costs;
        const int   nobj = static_cast<int>(problem.objects.size());
        for(int i = 0; i < static_cast<int>(problem.doors.size()); ++i)
        {
            const auto& d = problem.doors[static_cast<std::size_t>(i)];
            costs[{ActionType::kMove, d.room1, d.room2, i, algo::kNone}] = kCostMove;
            costs[{ActionType::kMove, d.room2, d.room1, i, algo::kNone}] = kCostMove;
            for(int o = 0; o < nobj; ++o)
            {
                costs[{ActionType::kMoveWithObject, d.room1, d.room2, i, o}] = kCostMoveWithObject;
                costs[{ActionType::kMoveWithObject, d.room2, d.room1, i, o}] = kCostMoveWithObject;
            }
        }
        for(int o = 0; o < nobj; ++o)
            for(int r = 0; r < static_cast<int>(problem.rooms.size()); ++r)
            {
                costs[{ActionType::kPickup, r, r, algo::kNone, o}]  = kCostPickup;
                costs[{ActionType::kRelease, r, r, algo::kNone, o}] = kCostRelease;
            }
        return costs;
    }
}
