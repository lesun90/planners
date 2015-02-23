// Shared main for the algorithm tests: initialises gflags, glog and gtest.
//   bazel test //tests/algo/...            (all tests)
//   bazel run  //tests/algo:rrt_test -- --v=1 --logtostderr
#include <gflags/gflags.h>
#include <glog/logging.h>
#include <gtest/gtest.h>

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    gflags::ParseCommandLineFlags(&argc, &argv, true);
    google::InitGoogleLogging(argv[0]);
    return RUN_ALL_TESTS();
}
