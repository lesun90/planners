#pragma once
// Task-and-motion problem (JETAI'16): a robot moves objects between rooms.
// Rooms are the cells of a coarse grid; doors connect rooms; every room has a
// depot where objects are released; every object has a goal room.

#include "le_planners/algo/types.hpp"
#include "le_planners/geometry/grid.hpp"
#include "le_planners/geometry/polygon.hpp"
#include "le_planners/scene/scene.hpp"

#include <array>
#include <string>
#include <vector>

namespace le_planners::tamp
{
    using Box = std::array<double, 4>;  // minx miny maxx maxy

    struct Room
    {
        std::vector<int> doors;
        Box              depot{};
        Box              box{};  // grid cell
    };

    struct Door
    {
        int room1 = 0;
        int room2 = 0;
        Box box{};
    };

    struct Object
    {
        int     goal_room = 0;
        Cfg     cfg{};    // initial pose
        Polygon shape;    // local frame
    };

    struct Problem
    {
        geometry::Grid2      grid;  // rooms = grid cells
        Cfg                  robot_init{};
        std::vector<Room>    rooms;
        std::vector<Door>    doors;
        std::vector<Object>  objects;
        std::vector<Polygon> obstacles;

        /// Room containing p (grid cell, clamped to the grid).
        [[nodiscard]] int RoomOf(const Point2& p) const { return grid.CellId(p); }

        /// Scene for collision checking and visualisation: obstacles + walls
        /// (walls of thickness 1 on the grid border).
        [[nodiscard]] Scene MakeScene() const;
    };

    /// Reads a TAMP problem file (data/tamp/Prob*.txt).
    [[nodiscard]] Problem LoadProblem(const std::string& path);

    // ---- planar transform helpers (x, y, theta) --------------------------
    [[nodiscard]] Cfg    Compose(const Cfg& a, const Cfg& b);  // a * b
    [[nodiscard]] Cfg    Inverse(const Cfg& a);
    [[nodiscard]] Point2 Apply(const Cfg& a, const Point2& p);
}
