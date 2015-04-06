#pragma once
// Locates config and data files whether the program runs under `bazel run`,
// as a plain binary in the runtime Docker image, or from a source checkout.
//
// Order: absolute path; $BUILD_WORKING_DIRECTORY/<p> (user-typed paths under
// bazel run); Bazel runfiles (_main/<p>); $LE_DATA_DIR/<p>; ./<p>.

#include <memory>
#include <string>

namespace le_planners::io
{
    class PathResolver
    {
    public:
        /// argv0 is used to locate the runfiles tree.
        explicit PathResolver(const std::string& argv0);
        ~PathResolver();
        PathResolver(const PathResolver&)            = delete;
        PathResolver& operator=(const PathResolver&) = delete;

        /// Existing file path for `p`, or throws ConfigError listing what was tried.
        [[nodiscard]] std::string Resolve(const std::string& p) const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };
}
