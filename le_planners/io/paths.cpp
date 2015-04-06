#include "le_planners/io/paths.hpp"

#include "le_planners/core/config.hpp"
#include "tools/cpp/runfiles/runfiles.h"

#include <cstdlib>
#include <filesystem>
#include <vector>

namespace le_planners::io
{
    using bazel::tools::cpp::runfiles::Runfiles;

    struct PathResolver::Impl
    {
        std::unique_ptr<Runfiles> runfiles;
    };

    PathResolver::PathResolver(const std::string& argv0) : impl_(std::make_unique<Impl>())
    {
        std::string error;
        impl_->runfiles.reset(Runfiles::Create(argv0, &error));  // null outside Bazel: that's fine
    }

    PathResolver::~PathResolver() = default;

    std::string PathResolver::Resolve(const std::string& p) const
    {
        namespace fs = std::filesystem;
        std::vector<std::string> tried;
        auto ok = [&](const std::string& c)
        {
            tried.push_back(c);
            std::error_code ec;
            return !c.empty() && fs::is_regular_file(c, ec);
        };
        if(fs::path(p).is_absolute())
        {
            if(ok(p))
                return p;
        }
        else
        {
            if(const char* wd = std::getenv("BUILD_WORKING_DIRECTORY"); wd && ok((fs::path(wd) / p).string()))
                return (fs::path(wd) / p).string();
            if(impl_->runfiles)
                for(const char* repo : {"_main/", "le_planners/"})
                    if(const auto r = impl_->runfiles->Rlocation(std::string(repo) + p); ok(r))
                        return r;
            if(const char* dd = std::getenv("LE_DATA_DIR"); dd && ok((fs::path(dd) / p).string()))
                return (fs::path(dd) / p).string();
            if(ok(p))
                return p;
        }
        std::string msg = "file not found: " + p + " (tried:";
        for(const auto& t : tried)
            msg += " " + t;
        throw ConfigError(msg + ")");
    }
}
