#include "le_planners/io/overrides.hpp"

#include "le_planners/core/config.hpp"

#include <google/protobuf/io/tokenizer.h>
#include <google/protobuf/text_format.h>

#include <vector>

namespace le_planners::io
{
    namespace
    {
        namespace pb = google::protobuf;

        std::vector<std::string> Split(const std::string& s, const char sep)
        {
            std::vector<std::string> out;
            std::string::size_type   from = 0;
            for(auto at = s.find(sep); at != std::string::npos; at = s.find(sep, from))
            {
                out.push_back(s.substr(from, at - from));
                from = at + 1;
            }
            out.push_back(s.substr(from));
            return out;
        }

        std::string FieldNames(const pb::Descriptor& d)
        {
            std::string names;
            for(int i = 0; i < d.field_count(); ++i)
                names += (names.empty() ? "" : ", ") + d.field(i)->name();
            return names.empty() ? "none" : names;
        }

        bool IsQuoted(const std::string& v)
        {
            return v.size() >= 2 && (v.front() == '"' || v.front() == '\'') && v.back() == v.front();
        }

        std::string Quote(const std::string& v)
        {
            std::string out = "\"";
            for(const char c : v)
            {
                if(c == '"' || c == '\\')
                    out += '\\';
                out += c;
            }
            return out + "\"";
        }

        class Errors : public pb::io::ErrorCollector
        {
        public:
            std::string text;
            void        RecordError(int /*line*/, int column, std::string_view message) override
            {
                text +=
                    (text.empty() ? "" : "; ") + std::string(message) + " (column " + std::to_string(column + 1) + ")";
            }
        };

        void SetField(pb::Message& msg, const pb::FieldDescriptor& field, const std::string& value,
                      const std::string& path)
        {
            const bool is_string =
                field.type() == pb::FieldDescriptor::TYPE_STRING || field.type() == pb::FieldDescriptor::TYPE_BYTES;
            std::string text = (is_string && !field.is_repeated() && !IsQuoted(value)) ? Quote(value) : value;
            // Setting a oneof member selects it: clear the oneof, or the parser
            // refuses a second member.
            if(const pb::OneofDescriptor* oneof = field.containing_oneof())
                msg.GetReflection()->ClearOneof(&msg, oneof);
            msg.GetReflection()->ClearField(&msg, &field);
            pb::TextFormat::Parser parser;
            Errors                 errors;
            parser.RecordErrorsTo(&errors);
            if(!parser.MergeFromString(field.name() + ": " + text, &msg))
                throw ConfigError("cannot set " + path + " to '" + value + "': " + errors.text);
        }

        std::string Names(const pb::OneofDescriptor& o)
        {
            std::string names;
            for(int i = 0; i < o.field_count(); ++i)
                names += (names.empty() ? "" : ", ") + o.field(i)->name();
            return names;
        }

        /// Walks `path` from `msg` and sets the last field. `prefix` is the part of
        /// the path already walked.
        void Assign(pb::Message& msg, const std::vector<std::string>& path, const std::size_t at,
                    const std::string& value, const std::string& prefix)
        {
            const pb::Descriptor&      desc  = *msg.GetDescriptor();
            const pb::FieldDescriptor* field = desc.FindFieldByName(path[at]);
            if(field == nullptr)
                throw ConfigError("unknown field '" + prefix + path[at] + "' (" + std::string(desc.full_name()) +
                                  " has: " + FieldNames(desc) + ")");
            const std::string here = prefix + path[at];
            if(at + 1 == path.size())
            {
                SetField(msg, *field, value, here);
                return;
            }
            if(field->cpp_type() != pb::FieldDescriptor::CPPTYPE_MESSAGE || field->is_repeated())
                throw ConfigError("cannot set '" + here + "." + path[at + 1] + "': " + here + " is not a message");
            // Walking into a oneof member that is not the one set would silently
            // replace the other (a coop config would become an empty rrt one).
            const pb::Reflection* refl = msg.GetReflection();
            if(const pb::OneofDescriptor* oneof = field->containing_oneof();
               oneof != nullptr && refl->HasOneof(msg, oneof) && refl->GetOneofFieldDescriptor(msg, oneof) != field)
            {
                const std::string set   = std::string(refl->GetOneofFieldDescriptor(msg, oneof)->name());
                const std::string owner = prefix.empty() ? std::string("the config") : prefix.substr(0, prefix.size() - 1);
                throw ConfigError("cannot set '" + here + "." + path[at + 1] + "': " + owner + " selects " + set +
                                  ", not " + std::string(field->name()) + " (" + std::string(oneof->name()) +
                                  " is one of: " + Names(*oneof) + "). To switch, set " + here + "={...}");
            }
            Assign(*refl->MutableMessage(&msg, field), path, at + 1, value, here + ".");
        }

        std::vector<std::string> ParsePath(const std::string& assignment, std::string& value)
        {
            const auto eq = assignment.find('=');
            if(eq == std::string::npos || eq == 0)
                throw ConfigError("expected path=value, got '" + assignment + "'");
            std::vector<std::string> path = Split(assignment.substr(0, eq), '.');
            for(const auto& p : path)
                if(p.empty())
                    throw ConfigError("empty field name in '" + assignment.substr(0, eq) + "'");
            value = assignment.substr(eq + 1);
            return path;
        }

        const pb::OneofDescriptor& PlannerOneof()
        {
            return *config::RunConfig::descriptor()->FindOneofByName("planner");
        }
    }

    void ApplyOverride(pb::Message& msg, const std::string& assignment)
    {
        std::string value;
        const auto  path = ParsePath(assignment, value);
        Assign(msg, path, 0, value, "");
    }

    void ApplyOverride(config::RunConfig& cfg, const std::string& assignment)
    {
        std::string value;
        auto        path = ParsePath(assignment, value);
        if(config::RunConfig::descriptor()->FindFieldByName(path.front()) == nullptr)
        {
            const std::string planner = PlannerName(cfg);
            if(planner.empty())
                throw ConfigError("unknown field '" + path.front() + "' (RunConfig has: " +
                                  FieldNames(*config::RunConfig::descriptor()) +
                                  "); a planner field needs a planner: select one first");
            path.insert(path.begin(), planner);
        }
        Assign(cfg, path, 0, value, "");
    }

    void SelectPlanner(config::RunConfig& cfg, const std::string& name)
    {
        const pb::FieldDescriptor* field = config::RunConfig::descriptor()->FindFieldByName(name);
        if(field == nullptr || field->containing_oneof() != &PlannerOneof())
            throw ConfigError("unknown planner '" + name + "' (planners: " + Names(PlannerOneof()) + ")");
        const std::string current = PlannerName(cfg);
        if(!current.empty() && current != name)
            throw ConfigError("the config already selects planner " + current + ", not " + name +
                              "; give " + name + " a config of its own, or a scene-only config (configs/scenarios/)");
        (void)cfg.GetReflection()->MutableMessage(&cfg, field);
    }

    std::string PlannerName(const config::RunConfig& cfg)
    {
        const auto* field = cfg.GetReflection()->GetOneofFieldDescriptor(cfg, &PlannerOneof());
        return field == nullptr ? std::string() : std::string(field->name());
    }

    const pb::Message* PlannerConfig(const config::RunConfig& cfg)
    {
        const auto* field = cfg.GetReflection()->GetOneofFieldDescriptor(cfg, &PlannerOneof());
        return field == nullptr ? nullptr : &cfg.GetReflection()->GetMessage(cfg, field);
    }
}
