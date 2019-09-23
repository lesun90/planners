# Adding a planner in 3 steps

The example below adds `straight_line`, a toy single-robot planner that steers straight at the goal. It is in the codebase as `le_planners/planners/example/straight_line_planner.cpp`, and its config is `configs/straight_line.textproto`.

## 1. The algorithm (reusable, optional)

If the algorithm is general, put it in its own header in `le_planners/algo/` as a template over the concepts it needs (`Vehicle`, `Roadmap`, ...). Add a usage-example test in `tests/algo/<name>_test.cpp`. The toy planner is short enough to live in the adapter.

## 2. The planner class + one registration line

```cpp
// le_planners/planners/example/straight_line_planner.cpp
#include "le_planners/planners/common.hpp"
#include "le_planners/proto/example.pb.h"        // your options message (step 3)

namespace le_planners::planners
{
    class StraightLinePlanner : public Planner
    {
    public:
        explicit StraightLinePlanner(const google::protobuf::Any& options)
        {
            config::StraightLineOptions defaults;
            defaults.set_max_steps(2000);
            opt_ = ResolveOptions(options, defaults);   // defaults + user's values
        }

        PlannerResult Solve(PlanningProblem& p, PlannerContext& ctx) override
        {
            RequireRobots(p, "straight_line", /*exactly_one=*/true);
            ...
            return Finish("straight_line", status, OneRobot(traj), p, ctx, start);
        }

    private:
        config::StraightLineOptions opt_;
    };
}

LE_REGISTER_PLANNER(le_planners::planners::StraightLinePlanner, "straight_line", "Steer straight at the goal (example)")
```

## 3. Build target + options + config

```python
# le_planners/planners/example/BUILD.bazel
le_component_library(        # alwayslink = True: keeps the static registration
    name = "straight_line_planner",
    srcs = ["straight_line_planner.cpp"],
    deps = ["//le_planners/planners:common", "//le_planners/proto:example_cc_proto", "@glog"],
)
```

Add the target to the `planners` list in `le_planners/planners/BUILD.bazel`.

Then define the options message in a new `.proto` file:

```proto
// le_planners/proto/example.proto
message StraightLineOptions { optional int32 max_steps = 1; }
```

And write the config:

```textproto
# configs/straight_line.textproto
scene { multi_robot { scene_file: "data/multi_robot/case1/case1.txt" query_file: "data/multi_robot/case1/case1query0.txt" num_robots: 1 } }
planner { type: "straight_line" options { [type.googleapis.com/le_planners.config.StraightLineOptions] { max_steps: 500 } } }
```

Finally, run it:

```
bazel run //apps/le_demo -- --config=configs/straight_line.textproto --viz=connect
```

## Why `alwayslink`?

The registration is a static object in a translation unit that nothing else references. Without `alwayslink = True`, the linker drops that object file, and the planner silently vanishes from `le_demo --list`. `le_component_library` (in `bazel/defs.bzl`) always sets it.
