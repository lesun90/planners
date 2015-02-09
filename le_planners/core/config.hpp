#pragma once
// Typed configuration helpers (Protocol Buffers, see docs/DECISIONS.md).

#include <google/protobuf/any.pb.h>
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

    /// Component options = `defaults` overlaid with the user's message packed in
    /// `any` (if any). Explicitly set fields win (all scalars are proto3 optional).
    template <typename Msg>
    [[nodiscard]] Msg ResolveOptions(const google::protobuf::Any& any, Msg defaults)
    {
        if(any.type_url().empty())
            return defaults;
        Msg user;
        if(!any.UnpackTo(&user))
            throw ConfigError("options have type '" + any.type_url() + "' but this component expects '" +
                              std::string(Msg::descriptor()->full_name()) + "'");
        defaults.MergeFrom(user);
        return defaults;
    }
}
