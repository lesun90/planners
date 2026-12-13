#pragma once
// Debug drawing: an algorithm shows what one iteration did, and why, in the
// viewer of ./le run --viz (scripts/le_viewer.html).
//
//   namespace debug = le_planners::algo::debug;
//   debug::Layers({"sample", "extension", "neighbourhood"});  // once, at the start
//   debug::Point("sample", XY(target));
//   debug::Line("extension", XY(tree[nearest].cfg), XY(x_new));
//   debug::Circle("neighbourhood", XY(x_new), radius);
//   debug::Label("task", XY(x_new), "pick b1");
//   debug::Value("parent", parent);                  // this iteration only
//   debug::Context("action", "(move r0 r1 d0)");     // until it changes
//   if(debug::Enabled())
//       debug::Note("new vertex " + std::to_string(vid) + ", 2 rewired");
//
// A drawing belongs to the iteration in which it is made (Termination::on_tick
// starts one): the viewer shows it at that iteration only, over the tree as it
// was then. Drawings made before the first iteration show at iteration 0. A
// layer is a name, written for a reader ("sample", "rewired"): the viewer gives
// each layer a colour and a switch, so its Layers panel is also the legend.
// Layers() declares them up front, in the order to list and colour them (the
// first gets blue); a layer it leaves out joins when first drawn.
//
// Words go under the viewer's play bar, in the iteration's details:
//   Note(text)          what the iteration did, in a sentence
//   Value(key, value)   a fact about this iteration (the nearest vertex, a cost)
//   Context(key, value) what holds from now on, until set again: the task
//                       action a tree extension serves, the current plan, a
//                       phase. An empty value removes the key.
//
// Without a viewer, nobody listens and every call returns at once. Guard work
// done only for the viewer (building a string, collecting points) with
// Enabled(). Standard library only.

#include "le_planners/algo/types.hpp"

#include <atomic>
#include <charconv>
#include <concepts>
#include <initializer_list>
#include <span>
#include <string_view>

namespace le_planners::algo::debug
{
    enum class Kind
    {
        kPoints,  ///< a dot at each point
        kLine,    ///< points[0] to points[1]
        kCircle,  ///< centre points[0], `radius`
        kPath,    ///< a polyline through the points
        kLabel,   ///< `text` at points[0]
    };

    struct Shape
    {
        Kind                    kind = Kind::kPoints;
        std::string_view        layer;
        std::span<const Point2> points;
        double                  radius = 0;
        std::string_view        text;
    };

    /// Receives what the algorithm shows (the viewer's trace writer, a test).
    /// It may be called from any thread that runs the planner.
    class Sink
    {
    public:
        virtual ~Sink()                       = default;
        virtual void Draw(const Shape& shape) = 0;
        virtual void Note(std::string_view text) = 0;
        /// `sticky`: Context (holds until set again), else Value (this iteration).
        virtual void Value(std::string_view key, std::string_view value, bool sticky) = 0;
        virtual void Layers(std::span<const std::string_view> names) = 0;
    };

    namespace detail
    {
        inline std::atomic<Sink*> sink{nullptr};

        inline Sink* Get() { return sink.load(std::memory_order_acquire); }

        /// A number as text: integers exactly, others to 6 significant digits.
        template <typename T>
        std::string_view Format(const T v, char (&buf)[32])
        {
            const auto r = std::is_integral_v<T> ? std::to_chars(buf, buf + sizeof buf, v)
                                                 : std::to_chars(buf, buf + sizeof buf, static_cast<double>(v),
                                                                 std::chars_format::general, 6);
            return {buf, static_cast<std::size_t>(r.ptr - buf)};
        }
    }

    /// Sends everything to `s` (nullptr: to nobody). Not owned.
    inline void SetSink(Sink* s) { detail::sink.store(s, std::memory_order_release); }

    /// True if a viewer listens: worth building a drawing or a string.
    [[nodiscard]] inline bool Enabled() { return detail::Get() != nullptr; }

    /// The layers the algorithm draws, in the order the viewer lists and
    /// colours them. Call it once, before the first iteration.
    inline void Layers(const std::initializer_list<std::string_view> names)
    {
        if(Sink* s = detail::Get())
            s->Layers({names.begin(), names.size()});
    }

    inline void Draw(const Kind kind, const std::string_view layer, const std::span<const Point2> points,
                     const double radius = 0, const std::string_view text = {})
    {
        if(Sink* s = detail::Get())
            s->Draw(Shape{.kind = kind, .layer = layer, .points = points, .radius = radius, .text = text});
    }

    inline void Point(const std::string_view layer, const Point2& p) { Draw(Kind::kPoints, layer, {&p, 1}); }

    inline void Points(const std::string_view layer, const std::span<const Point2> points)
    {
        if(!points.empty())
            Draw(Kind::kPoints, layer, points);
    }

    inline void Line(const std::string_view layer, const Point2& a, const Point2& b)
    {
        const Point2 ends[2] = {a, b};
        Draw(Kind::kLine, layer, ends);
    }

    inline void Circle(const std::string_view layer, const Point2& center, const double radius)
    {
        Draw(Kind::kCircle, layer, {&center, 1}, radius);
    }

    inline void Path(const std::string_view layer, const std::span<const Point2> points)
    {
        if(points.size() >= 2)
            Draw(Kind::kPath, layer, points);
    }

    inline void Label(const std::string_view layer, const Point2& at, const std::string_view text)
    {
        Draw(Kind::kLabel, layer, {&at, 1}, 0, text);
    }

    /// What this iteration did, in words. Several notes in one iteration show
    /// one per line.
    inline void Note(const std::string_view text)
    {
        if(Sink* s = detail::Get())
            s->Note(text);
    }

    /// A fact about this iteration, shown as "key: value" in its details.
    inline void Value(const std::string_view key, const std::string_view value)
    {
        if(Sink* s = detail::Get())
            s->Value(key, value, false);
    }
    inline void Value(const std::string_view key, const char* value) { Value(key, std::string_view(value)); }
    template <typename T>
        requires std::integral<T> || std::floating_point<T>
    void Value(const std::string_view key, const T value)
    {
        if(Sink* s = detail::Get())
        {
            char buf[32];
            s->Value(key, detail::Format(value, buf), false);
        }
    }

    /// What holds from this iteration on, until set again (empty: no longer).
    inline void Context(const std::string_view key, const std::string_view value)
    {
        if(Sink* s = detail::Get())
            s->Value(key, value, true);
    }
    inline void Context(const std::string_view key, const char* value) { Context(key, std::string_view(value)); }
    template <typename T>
        requires std::integral<T> || std::floating_point<T>
    void Context(const std::string_view key, const T value)
    {
        if(Sink* s = detail::Get())
        {
            char buf[32];
            s->Value(key, detail::Format(value, buf), true);
        }
    }
}
