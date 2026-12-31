cmake_minimum_required(VERSION 3.22)
project(depthai_ros_driver VERSION 3.5.0)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_BUILD_SHARED_LIBS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-deprecated-declarations
                    -Wno-maybe-uninitialized)
endif()
# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
find_package(backward_ros REQUIRED)
find_package(depthai 3.12.0 CONFIG REQUIRED)
ament_auto_find_build_dependencies()

include_directories(include)

set(COMMON_LIB_NAME ${PROJECT_NAME}_common)
add_library(
  ${COMMON_LIB_NAME} SHARED
  src/utils.cpp
  src/dai_nodes/base_node.cpp
  src/dai_nodes/sys_logger.cpp
  src/dai_nodes/sensors/img_pub.cpp
  src/dai_nodes/sensors/sensor_helpers.cpp
  src/param_handlers/driver_param_handler.cpp
  src/param_handlers/imu_param_handler.cpp
  src/param_handlers/nn_param_handler.cpp
  src/param_handlers/sensor_param_handler.cpp
  src/param_handlers/feature_tracker_param_handler.cpp
  src/param_handlers/rgbd_param_handler.cpp
  src/param_handlers/vio_param_handler.cpp
  # src/param_handlers/slam_param_handler.cpp (requires depthai built with RTABMAP support)
  src/param_handlers/stereo_param_handler.cpp
  src/param_handlers/thermal_param_handler.cpp
  src/param_handlers/tof_param_handler.cpp
  src/param_handlers/pipeline_gen_param_handler.cpp
  src/param_handlers/sync_param_handler.cpp)

target_link_libraries(
  ${COMMON_LIB_NAME}
  PUBLIC ${COMMON_DEPS}
  camera_info_manager::camera_info_manager
  ${sensor_msgs_TARGETS}
  cv_bridge::cv_bridge
  depthai_bridge::depthai_bridge
  depthai::core
  image_transport::image_transport
  rclcpp::rclcpp
  diagnostic_updater::diagnostic_updater
  ${diagnostic_msgs_TARGETS}
  ${ffmpeg_image_transport_msgs_TARGETS})

set(SENSOR_LIB_NAME ${PROJECT_NAME}_sensor_nodes)
add_library(
  ${SENSOR_LIB_NAME} SHARED
  src/dai_nodes/sensors/apriltag.cpp
  src/dai_nodes/sensors/imu.cpp
  src/dai_nodes/sensors/camera.cpp
  src/dai_nodes/sensors/feature_tracker.cpp
  src/dai_nodes/sensors/sensor_wrapper.cpp
  src/dai_nodes/sensors/stereo.cpp
  src/dai_nodes/sensors/thermal.cpp
  src/dai_nodes/sensors/rgbd.cpp
  src/dai_nodes/sensors/vio.cpp
  # src/dai_nodes/sensors/slam.cpp (requires depthai built with RTABMAP support)
  src/dai_nodes/sensors/tof.cpp
  src/dai_nodes/sensors/sync.cpp)

target_link_libraries(
  ${SENSOR_LIB_NAME}
  PUBLIC
  ${SENSOR_DEPS}
  ${COMMON_LIB_NAME}
  cv_bridge::cv_bridge
  ${sensor_msgs_TARGETS}
  image_transport::image_transport
  camera_info_manager::camera_info_manager
  depthai::core
  depthai_bridge::depthai_bridge
  rclcpp::rclcpp
  diagnostic_updater::diagnostic_updater
  ${geometry_msgs_TARGETS}
  ${depthai_ros_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${vision_msgs_TARGETS}
  tf2_ros::tf2_ros)

set(NN_LIB_NAME ${PROJECT_NAME}_nn_nodes)
add_library(
  ${NN_LIB_NAME} SHARED
  src/dai_nodes/nn/nn_wrapper.cpp src/dai_nodes/nn/spatial_nn_wrapper.cpp
  src/dai_nodes/nn/segmentation.cpp)

target_link_libraries(
  ${NN_LIB_NAME}
  PUBLIC ${COMMON_LIB_NAME} depthai::core depthai_bridge::depthai_bridge
  rclcpp::rclcpp ${vision_msgs_TARGETS} ${depthai_ros_msgs_TARGETS})

add_library(
  ${PROJECT_NAME} SHARED
  src/driver.cpp src/lifecycle_driver.cpp src/pipeline/pipeline_generator.cpp
  src/pipeline/base_pipeline.cpp src/pipeline/base_types.cpp)

target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC ${SENSOR_LIB_NAME}
  ${NN_LIB_NAME}
  ${COMMON_LIB_NAME}
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  depthai::core
  ${rclcpp_components_TARGETS}
  ${std_srvs_TARGETS}
  ${pluginlib_TARGETS})
rclcpp_components_register_node(${PROJECT_NAME} PLUGIN
  "${PROJECT_NAME}::Driver" EXECUTABLE driver)
rclcpp_components_register_node(${PROJECT_NAME} PLUGIN
  "${PROJECT_NAME}::LifecycleDriver" EXECUTABLE driver_lifecycle)
pluginlib_export_plugin_description_file(${PROJECT_NAME} plugins.xml)

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(camera_info_manager cv_bridge depthai_bridge depthai
  diagnostic_updater rclcpp_lifecycle std_srvs)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

install(
  TARGETS ${PROJECT_NAME} ${SENSOR_LIB_NAME} ${NN_LIB_NAME} ${COMMON_LIB_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES
  DESTINATION include/${PROJECT_NAME})

install(EXPORT ${PROJECT_NAME}Targets DESTINATION share/${PROJECT_NAME}/cmake)
ament_python_install_package(${PROJECT_NAME})

ament_export_include_directories(include/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
if(BUILD_TESTING AND TEST_DEPTHAI_ROS_DRIVER)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(image_publisher_link_test test/ImagePublisherLinkTest.cpp)
  target_link_libraries(image_publisher_link_test ${COMMON_LIB_NAME})
  ament_add_gtest(sys_logger_test test/SysLoggerTest.cpp)
  target_link_libraries(sys_logger_test ${COMMON_LIB_NAME})
  ament_add_gtest(phase2_test test/Phase2Test.cpp)
  target_link_libraries(phase2_test ${PROJECT_NAME})
  ament_add_gtest(phase3_test test/Phase3Test.cpp)
  target_link_libraries(phase3_test ${PROJECT_NAME})
  ament_add_gtest(phase5_test test/Phase5Test.cpp)
  target_link_libraries(phase5_test ${PROJECT_NAME})
  ament_add_gtest(output_rotation_device_test test/OutputRotationDeviceTest.cpp TIMEOUT 180)
  target_link_libraries(output_rotation_device_test ${PROJECT_NAME})
  ament_add_gtest(driver_lifecycle_test test/DriverLifecycleTest.cpp TIMEOUT 60)
  target_link_libraries(driver_lifecycle_test ${PROJECT_NAME})
  # Integration tests
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  function(add_ros_isolated_launch_test path)
      set(RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
      add_launch_test("${path}" RUNNER "${RUNNER}" ${ARGN})
  endfunction()
  add_ros_isolated_launch_test(test/test_mounting.py)
  add_ros_isolated_launch_test(test/test_component_unload.py TIMEOUT 120)
  add_ros_isolated_launch_test(test/test_imu_defaults.py)
  add_ros_isolated_launch_test(test/test_encoded_outputs.py TIMEOUT 120)
  add_ros_isolated_launch_test(test/test_feature_camera.py TIMEOUT 180)
  add_ros_isolated_launch_test(test/test_synced_compression.py)
  add_ros_isolated_launch_test(test/test_sensor_orientation.py)
  add_ros_isolated_launch_test(test/test_output_sizes.py)
  add_ros_isolated_launch_test(test/test_driver.py)
  add_ros_isolated_launch_test(test/test_rgbd_pcl.py)
  add_ros_isolated_launch_test(test/test_detections.py)
  add_ros_isolated_launch_test(test/test_spatial_detections.py)
  add_ros_isolated_launch_test(test/test_rs_compat.py)
  add_ros_isolated_launch_test(test/test_compressed_mjpg.py)
  add_ros_isolated_launch_test(test/test_low_bandwidth.py)
  add_ros_isolated_launch_test(test/test_compressed_ffmpeg.py)
  add_ros_isolated_launch_test(test/test_neural_depth.py)
  add_ros_isolated_launch_test(test/test_segmentation.py)
  add_ros_isolated_launch_test(test/test_vio.py)
endif()
ament_package()
