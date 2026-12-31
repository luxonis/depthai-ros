#include <gtest/gtest.h>

#include <stdexcept>

#include "depthai_ros_driver/utils.hpp"

TEST(Phase5Utils, ParsesUnifiedDepthAlgorithms) {
    using depthai_ros_driver::utils::parseDepthAlgorithm;

    EXPECT_EQ(parseDepthAlgorithm("AUTO"), dai::node::Depth::Algorithm::AUTO);
    EXPECT_EQ(parseDepthAlgorithm("stereo"), dai::node::Depth::Algorithm::STEREO);
    EXPECT_EQ(parseDepthAlgorithm("NEURAL"), dai::node::Depth::Algorithm::NEURAL);
    EXPECT_EQ(parseDepthAlgorithm("neural_assisted_stereo"), dai::node::Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    EXPECT_EQ(parseDepthAlgorithm("TOF"), dai::node::Depth::Algorithm::TOF);
    EXPECT_EQ(parseDepthAlgorithm("gpu_stereo"), dai::node::Depth::Algorithm::GPU_STEREO);
    EXPECT_EQ(parseDepthAlgorithm("TOF_STEREO_FUSION"), dai::node::Depth::Algorithm::TOF_STEREO_FUSION);
    EXPECT_THROW(parseDepthAlgorithm("UNKNOWN_DEPTH"), std::invalid_argument);
}
