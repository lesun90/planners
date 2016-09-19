#pragma once
// Reservation-table checks shared by the prioritised planners.
// Standard library only.

#include "le_planners/algo/follow_reserved.hpp"
#include "le_planners/algo/tree.hpp"
#include "le_planners/algo/types.hpp"

#include <algorithm>
#include <vector>

namespace le_planners::algo
{
    namespace detail
    {
        /// The robot's final position must stay clear
        /// of where the other robots are after it arrives.
        inline bool EndClearOfReserved(const std::vector<Point2>& path, const ReservationTable& reserved, const int self,
                                       const double clearance)
        {
            for(int r = 0; r < static_cast<int>(reserved.size()); ++r)
            {
                if(r == self)
                    continue;
                const auto& other = reserved[static_cast<std::size_t>(r)];
                if(path.size() <= other.size())
                    for(std::size_t i = path.size(); i < other.size(); ++i)
                        if(PointDistance(path.back(), other[i]) < clearance)
                            return false;
            }
            return true;
        }

        inline bool ClearOfReserved(const Point2& p, const int time, const ReservationTable& reserved, const int self,
                                    const double clearance)
        {
            for(int r = 0; r < static_cast<int>(reserved.size()); ++r)
            {
                const auto& other = reserved[static_cast<std::size_t>(r)];
                if(r == self || other.empty())
                    continue;
                const int id = std::min(time, static_cast<int>(other.size()) - 1);
                if(PointDistance(p, other[static_cast<std::size_t>(id)]) < clearance)
                    return false;
            }
            return true;
        }

        inline std::vector<Point2> XYs(const Trajectory& t)
        {
            std::vector<Point2> out;
            for(const auto& c : t.cfgs)
                out.push_back(XY(c));
            return out;
        }
    }
}
