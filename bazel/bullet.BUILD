# System Bullet from apt (libbullet-dev). Headers: /usr/include/bullet.
load("@rules_cc//cc:defs.bzl", "cc_library")

cc_library(
    name = "bullet",
    hdrs = glob(["include/bullet/**/*.h"]),
    includes = ["include/bullet"],
    linkopts = [
        "-lBulletDynamics",
        "-lBulletCollision",
        "-lLinearMath",
    ],
    visibility = ["//visibility:public"],
)
