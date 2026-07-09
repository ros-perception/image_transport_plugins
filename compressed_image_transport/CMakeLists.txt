cmake_minimum_required(VERSION 3.20)

project(compressed_image_transport)

# The C++ standard (cxx_std_20) comes from the
# ament_cmake_ros_core::ament_ros_defaults INTERFACE target, which is linked
# into each target below and propagated to consumers as a minimum standard.

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)

include_directories(include)

add_library(
  ${PROJECT_NAME}
  SHARED
  src/compressed_publisher.cpp
  src/compressed_subscriber.cpp
)

target_link_libraries(${PROJECT_NAME}
  ament_cmake_ros_core::ament_ros_defaults
  ${OpenCV_LIBRARIES}
  image_transport::image_transport
  cv_bridge::cv_bridge
  rcl_interfaces::rcl_interfaces
  rclcpp::rclcpp
  pluginlib::pluginlib
  ${sensor_msgs_TARGETS}
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY "include/"
  DESTINATION include
)
pluginlib_export_plugin_description_file(image_transport compressed_plugins.xml)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_compressed_publisher_parameters
    test/test_compressed_publisher_parameters.cpp)
  target_link_libraries(test_compressed_publisher_parameters ${PROJECT_NAME})

  # Codec-level round-trip: exercises the JPEG/PNG codecs directly (OpenCV),
  # with no ROS node or transport.
  ament_add_gtest(test_compressed_roundtrip test/test_compressed_roundtrip.cpp)
  target_include_directories(test_compressed_roundtrip PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_compressed_roundtrip
    ament_cmake_ros_core::ament_ros_defaults
    ${OpenCV_LIBRARIES})

  # End-to-end integration over the "compressed" image transport through a real
  # node, plus a pluginlib-discovery check.
  ament_add_gtest(test_compressed_transport test/test_compressed_transport.cpp)
  target_link_libraries(test_compressed_transport
    image_transport::image_transport
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS})
endif()

ament_package()
