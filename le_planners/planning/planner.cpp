#include "le_planners/planning/planner.hpp"

#include <bit>
#include <cstdint>
#include <iterator>

namespace le_planners
{
    namespace
    {
        /// 64-bit FNV-1a.
        class Fnv1a
        {
        public:
            void Bytes(const void* data, const std::size_t n)
            {
                const auto* p = static_cast<const unsigned char*>(data);
                for(std::size_t i = 0; i < n; ++i)
                {
                    h_ ^= p[i];
                    h_ *= 0x100000001b3ull;
                }
            }
            void Int(const std::int64_t v) { Bytes(&v, sizeof v); }
            void Real(const double v)
            {
                // Bit pattern, with -0.0 folded into 0.0 so it can't flip a fingerprint.
                const std::uint64_t bits = std::bit_cast<std::uint64_t>(v == 0.0 ? 0.0 : v);
                Bytes(&bits, sizeof bits);
            }
            template <typename Range>
            void Reals(const Range& xs)
            {
                Int(static_cast<std::int64_t>(std::size(xs)));
                for(const double x : xs)
                    Real(x);
            }
            [[nodiscard]] std::uint64_t Value() const { return h_; }

        private:
            std::uint64_t h_ = 0xcbf29ce484222325ull;
        };
    }

    std::uint64_t Fingerprint(const PlannerResult& r)
    {
        Fnv1a h;
        h.Int(static_cast<std::int64_t>(r.status));
        h.Int(static_cast<std::int64_t>(r.solution.robots.size()));
        for(const auto& t : r.solution.robots)
        {
            h.Int(static_cast<std::int64_t>(t.states.size()));
            for(const auto& s : t.states)
                h.Reals(s);
            h.Int(static_cast<std::int64_t>(t.cfgs.size()));
            for(const auto& c : t.cfgs)
                h.Reals(c);
        }
        h.Int(static_cast<std::int64_t>(r.discrete_paths.size()));
        for(const auto& path : r.discrete_paths)
        {
            h.Int(static_cast<std::int64_t>(path.size()));
            for(const int v : path)
                h.Int(v);
        }
        h.Int(static_cast<std::int64_t>(r.tracks.size()));
        for(const auto& t : r.tracks)
        {
            h.Bytes(t.name.data(), t.name.size());
            h.Int(static_cast<std::int64_t>(t.cfgs.size()));
            for(const auto& c : t.cfgs)
                h.Reals(c);
        }
        return h.Value();
    }

    std::string ToString(const PlanStatus s)
    {
        switch(s)
        {
        case PlanStatus::kSolved:
            return "solved";
        case PlanStatus::kNotSolved:
            return "not_solved";
        case PlanStatus::kInvalidStart:
            return "invalid_start";
        case PlanStatus::kFailed:
            return "failed";
        }
        return "unknown";
    }
}
