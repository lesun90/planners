# Rerun C++ SDK installed by the Docker `rerun-sdk` stage into /opt/rerun
# (cmake --install, RERUN_DOWNLOAD_AND_BUILD_ARROW=ON, static Arrow).
#
# Static archives must be linked in dependency order, so each one is its own
# target and `deps` give the order (as in rerun_sdkTargets.cmake):
#   rerun_sdk -> rerun_c, arrow -> arrow_bundled_dependencies
# lib/libmimalloc.a is a duplicate of the bundled dependencies and is not used.
load("@rules_cc//cc:defs.bzl", "cc_import", "cc_library")

cc_import(
    name = "arrow_bundled_dependencies",
    static_library = "lib/libarrow_bundled_dependencies.a",
)

cc_import(
    name = "arrow",
    static_library = "lib/libarrow.a",
    deps = [":arrow_bundled_dependencies"],
)

cc_import(
    name = "rerun_c",
    static_library = "lib/librerun_c__linux_x64.a",
)

cc_import(
    name = "rerun_sdk_lib",
    static_library = "lib/librerun_sdk.a",
    deps = [
        ":arrow",
        ":rerun_c",
    ],
)

cc_library(
    name = "rerun_sdk",
    hdrs = glob(["include/**/*.hpp", "include/**/*.h"]),
    includes = ["include"],
    linkopts = [
        "-lpthread",
        "-ldl",
        "-lm",
    ],
    visibility = ["//visibility:public"],
    deps = [":rerun_sdk_lib"],
)
