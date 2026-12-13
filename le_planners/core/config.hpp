#pragma once
// Typed configuration helpers (Protocol Buffers, see docs/DECISIONS.md).

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

#include <stdexcept>
#include <string>

namespace le_planners
{
    /// Invalid configuration or input file.
    class ConfigError : public std::runtime_error
    {
    public:
        using std::runtime_error::runtime_error;
    };

    /// A component's options: `defaults` overlaid with the fields the user set in
    /// `user`, which must be a `Msg`. Explicitly set fields win (all scalars are
    /// proto3 optional).
    template <typename Msg>
    [[nodiscard]] Msg ResolveOptions(const google::protobuf::Message& user, Msg defaults)
    {
        if(user.GetDescriptor() != Msg::descriptor())
            throw ConfigError("options have type '" + std::string(user.GetDescriptor()->full_name()) +
                              "' but this component expects '" + std::string(Msg::descriptor()->full_name()) + "'");
        defaults.MergeFrom(static_cast<const Msg&>(user));
        return defaults;
    }

    /// The member set in a selector: a message with one oneof whose fields are
    /// named after registered components (RobotConfig, AbstractionConfig,
    /// SearchConfig), each holding that component's options.
    struct Selection
    {
        std::string                      name;
        const google::protobuf::Message* options = nullptr;  // the member's message (defaults if unset)
    };

    /// The member set in `selector`, or the member named `default_name` (with
    /// default options) when none is set.
    [[nodiscard]] inline Selection Selected(const google::protobuf::Message& selector, const std::string& default_name)
    {
        const auto* desc  = selector.GetDescriptor();
        const auto* refl  = selector.GetReflection();
        const auto* oneof = desc->oneof_decl_count() == 1 ? desc->oneof_decl(0) : nullptr;
        if(oneof == nullptr)
            throw ConfigError(std::string(desc->full_name()) + " is not a selector (it needs exactly one oneof)");
        const google::protobuf::FieldDescriptor* field = refl->GetOneofFieldDescriptor(selector, oneof);
        if(field == nullptr)
            field = desc->FindFieldByName(default_name);
        if(field == nullptr || field->containing_oneof() != oneof)
            throw ConfigError(std::string(desc->full_name()) + " has no member '" + default_name + "'");
        return {std::string(field->name()), &refl->GetMessage(selector, field)};
    }
}
