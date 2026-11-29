cmake_minimum_required(VERSION 3.16)
project(object_pose)

find_package(ament_cmake REQUIRED)
find_package(
  Eigen3
  REQUIRED
  NO_MODULE
)

add_library(
  object_pose
  SHARED
    src/cube_pose_estimator.cpp
    src/plane_fitting.cpp
    src/object_tracker.cpp
)
target_compile_features(
  object_pose
  PUBLIC
    cxx_std_17
)
target_compile_options(
  object_pose
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)
target_include_directories(
  object_pose
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(
  object_pose
  PUBLIC
    Eigen3::Eigen
)

install(
  TARGETS
    object_pose
  EXPORT
    export_object_pose
  ARCHIVE DESTINATION
    lib
  LIBRARY DESTINATION
    lib
  RUNTIME DESTINATION
    bin
)
install(
  DIRECTORY
    include/
  DESTINATION
    include
)
install(
  FILES
    README.md
  DESTINATION
    share/${PROJECT_NAME}
)

ament_export_targets(export_object_pose HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
