cmake_minimum_required(VERSION 3.16)
project(object_visualization)

find_package(ament_cmake REQUIRED)
find_package(
  OpenCV
  REQUIRED
  COMPONENTS
    core
    imgproc
    highgui
)

add_library(
  object_visualization
  SHARED
    src/visualizer.cpp
)
target_compile_features(
  object_visualization
  PUBLIC
    cxx_std_17
)
target_compile_options(
  object_visualization
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)
target_include_directories(
  object_visualization
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(
  object_visualization
  PUBLIC
    opencv_core
  PRIVATE
    opencv_imgproc
    opencv_highgui
)

install(
  TARGETS
    object_visualization
  EXPORT
    export_object_visualization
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

ament_export_targets(export_object_visualization HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV)
ament_package()
