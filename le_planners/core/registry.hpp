#pragma once
// Self-registering factories (one registry per component family).
//
//   LE_REGISTER_PLANNER(RrtPlanner, config::RrtConfig, "rrt", "Kinodynamic RRT");
//
// The name is the component's field in its config message: planners are the
// members of RunConfig's `planner` oneof, vehicles those of RobotConfig, and so
// on. The second argument is that field's message, which the factory receives
// (see ResolveOptions in config.hpp). le_demo checks at startup that every
// registration matches its field.
//
// The macro creates a static object whose initialiser adds the factory to the
// registry before main(). Libraries containing registrations must be linked
// with alwayslink = True (see bazel/defs.bzl: le_component_library).

#include <google/protobuf/descriptor.h>

#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace le_planners
{
    template <typename Base, typename... Args>
    class Registry
    {
    public:
        using Factory = std::function<std::unique_ptr<Base>(Args...)>;
        /// Returns the descriptor of the component's options message. A function,
        /// not a value: registration runs before main(), and descriptors are built
        /// on first use.
        using OptionsType = const google::protobuf::Descriptor* (*)();

        struct Entry
        {
            std::string name;
            std::string description;
            OptionsType options;
            Factory     factory;
        };

        /// The only singleton in le_planners (function-local static, thread-safe init).
        static Registry& Instance()
        {
            static Registry r;
            return r;
        }

        bool Add(std::string name, std::string description, OptionsType options, Factory f)
        {
            const auto key = name;
            if(entries_.contains(key))
                throw std::logic_error("duplicate registration: " + key);
            entries_.emplace(key, Entry{std::move(name), std::move(description), options, std::move(f)});
            return true;
        }

        [[nodiscard]] bool Has(const std::string& name) const { return entries_.contains(name); }

        /// The registered entry for `name`, or nullptr.
        [[nodiscard]] const Entry* Find(const std::string& name) const
        {
            const auto it = entries_.find(name);
            return it == entries_.end() ? nullptr : &it->second;
        }

        [[nodiscard]] std::unique_ptr<Base> Create(const std::string& name, Args... args) const
        {
            const auto it = entries_.find(name);
            if(it == entries_.end())
            {
                std::string known;
                for(const auto& [k, e] : entries_)
                    known += (known.empty() ? "" : ", ") + k;
                throw std::invalid_argument("unknown component '" + name + "' (known: " + known + ")");
            }
            return it->second.factory(std::forward<Args>(args)...);
        }

        [[nodiscard]] std::vector<const Entry*> List() const
        {
            std::vector<const Entry*> out;
            for(const auto& [k, e] : entries_)
                out.push_back(&e);
            return out;
        }

    private:
        Registry() = default;
        std::map<std::string, Entry> entries_;
    };
}

#define LE_CONCAT_INNER(a, b) a##b
#define LE_CONCAT(a, b)       LE_CONCAT_INNER(a, b)

/// Registers `Class` (constructible from the registry's Args...) under `name`.
/// `Options` is the protobuf message the component reads its options from.
#define LE_REGISTER_IN(RegistryType, Class, Options, name, description)                                           \
    namespace                                                                                                      \
    {                                                                                                              \
        [[maybe_unused]] const bool LE_CONCAT(kLeRegistered_, __COUNTER__) = RegistryType::Instance().Add(        \
            name, description, &Options::descriptor,                                                               \
            [](auto&&... args) { return std::make_unique<Class>(std::forward<decltype(args)>(args)...); });      \
    }
