#include <gtest/gtest.h>

#include <stdexcept>

#include "depthai_ros_driver/dai_nodes/sensors/apriltag.hpp"
#include "depthai_ros_driver/utils.hpp"

TEST(Phase3Utils, ParsesTrackerTypesAndPolicies) {
    using depthai_ros_driver::utils::parseTrackerIdAssignmentPolicy;
    using depthai_ros_driver::utils::parseTrackerType;

    EXPECT_EQ(parseTrackerType("SHORT_TERM_IMAGELESS"), dai::TrackerType::SHORT_TERM_IMAGELESS);
    EXPECT_EQ(parseTrackerType("short_term_kcf"), dai::TrackerType::SHORT_TERM_KCF);
    EXPECT_EQ(parseTrackerType("ZERO_TERM_IMAGELESS"), dai::TrackerType::ZERO_TERM_IMAGELESS);
    EXPECT_EQ(parseTrackerType("ZERO_TERM_COLOR_HISTOGRAM"), dai::TrackerType::ZERO_TERM_COLOR_HISTOGRAM);
    EXPECT_THROW(parseTrackerType("INVALID_TRACKER"), std::invalid_argument);

    EXPECT_EQ(parseTrackerIdAssignmentPolicy("UNIQUE_ID"), dai::TrackerIdAssignmentPolicy::UNIQUE_ID);
    EXPECT_EQ(parseTrackerIdAssignmentPolicy("smallest_id"), dai::TrackerIdAssignmentPolicy::SMALLEST_ID);
    EXPECT_THROW(parseTrackerIdAssignmentPolicy("RANDOM_ID"), std::invalid_argument);
}

TEST(Phase3Utils, ParsesAprilTagFamilies) {
    using depthai_ros_driver::utils::parseAprilTagFamily;

    EXPECT_EQ(parseAprilTagFamily("TAG_36H11"), dai::AprilTagConfig::Family::TAG_36H11);
    EXPECT_EQ(parseAprilTagFamily("tag_25h9"), dai::AprilTagConfig::Family::TAG_25H9);
    EXPECT_EQ(parseAprilTagFamily("TAG_16H5"), dai::AprilTagConfig::Family::TAG_16H5);
    EXPECT_EQ(parseAprilTagFamily("TAG_CIR21H7"), dai::AprilTagConfig::Family::TAG_CIR21H7);
    EXPECT_EQ(parseAprilTagFamily("TAG_STAND41H12"), dai::AprilTagConfig::Family::TAG_STAND41H12);
    EXPECT_THROW(parseAprilTagFamily("TAG_UNKNOWN"), std::invalid_argument);
}

TEST(AprilTagConverter, ConvertsTagsToDetection2DArray) {
    dai::AprilTags tags;
    dai::AprilTag tag;
    tag.id = 42;
    tag.decisionMargin = 88.5f;
    tag.topLeft = {100.0f, 50.0f};
    tag.topRight = {200.0f, 50.0f};
    tag.bottomRight = {200.0f, 150.0f};
    tag.bottomLeft = {100.0f, 150.0f};
    tags.aprilTags.push_back(tag);

    const rclcpp::Time stamp(123, 456000000);
    const auto msg = depthai_ros_driver::dai_nodes::AprilTag::toDetection2DArray(tags, "oak_rgb_camera_optical_frame", stamp);

    EXPECT_EQ(msg.header.frame_id, "oak_rgb_camera_optical_frame");
    EXPECT_EQ(msg.header.stamp.sec, 123);
    EXPECT_EQ(msg.header.stamp.nanosec, 456000000u);
    ASSERT_EQ(msg.detections.size(), 1u);
    const auto& det = msg.detections[0];
    EXPECT_DOUBLE_EQ(det.bbox.center.position.x, 150.0);
    EXPECT_DOUBLE_EQ(det.bbox.center.position.y, 100.0);
    EXPECT_DOUBLE_EQ(det.bbox.size_x, 100.0);
    EXPECT_DOUBLE_EQ(det.bbox.size_y, 100.0);
    ASSERT_EQ(det.results.size(), 1u);
    EXPECT_EQ(det.results[0].hypothesis.class_id, "42");
    EXPECT_FLOAT_EQ(det.results[0].hypothesis.score, 88.5f);
}
