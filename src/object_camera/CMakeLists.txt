cmake_minimum_required(VERSION 3.16)
project(object_camera)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(realsense2_camera_msgs REQUIRED)
find_package(object_detector REQUIRED)
find_package(object_pose REQUIRED)
find_package(object_interfaces REQUIRED)
find_package(object_visualization REQUIRED)
find_package(Threads REQUIRED)
find_package(
  OpenCV
  REQUIRED
  COMPONENTS
    core
    calib3d
)

add_executable(
  object_perception_node
  src/object_perception_node.cpp
  src/camera_receiver.cpp
  src/roi_point_cloud.cpp
)
target_compile_features(
  object_perception_node
  PRIVATE
    cxx_std_17
)
target_compile_options(
  object_perception_node
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)
ament_target_dependencies(
  object_perception_node
  rclcpp
  sensor_msgs
  message_filters
  cv_bridge
  realsense2_camera_msgs
  object_interfaces
)
target_link_libraries(
  object_perception_node
  object_detector::object_detector
  object_pose::object_pose
  object_visualization::object_visualization
  opencv_calib3d
  Threads::Threads
)

install(
  TARGETS
    object_perception_node
  DESTINATION
    lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    launch/
  DESTINATION
    share/${PROJECT_NAME}/launch
)
install(
  FILES
    README.md
  DESTINATION
    share/${PROJECT_NAME}
)

ament_package()
