# Rerun C++ SDK installed by the Docker `rerun-sdk` stage into /opt/rerun
# (cmake --install, RERUN_DOWNLOAD_AND_BUILD_ARROW=ON, static Arrow).
load("@rules_cc//cc:defs.bzl", "cc_library")

cc_library(
    name = "rerun_sdk",
    srcs = glob(
        ["lib/*.a"],
        allow_empty = False,
    ),
    hdrs = glob(["include/**/*.hpp", "include/**/*.h"]),
    includes = ["include"],
    linkopts = [
        "-lpthread",
        "-ldl",
    ],
    # Static archives depend on each other: keep every object.
    alwayslink = True,
    visibility = ["//visibility:public"],
)
