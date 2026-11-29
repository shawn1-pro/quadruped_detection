cmake_minimum_required(VERSION 3.16)
project(object_detector)

find_package(ament_cmake REQUIRED)
find_package(
  OpenCV
  REQUIRED
  COMPONENTS
    core
    imgproc
)

set(
  ONNXRUNTIME_ROOT
  ""
  CACHE PATH
    "ONNX Runtime C++ SDK 根目录"
)
find_path(
  ONNXRUNTIME_INCLUDE_DIR
  NAMES
    onnxruntime_cxx_api.h
  HINTS
    "${ONNXRUNTIME_ROOT}"
  PATH_SUFFIXES
    include
    include/onnxruntime
)
find_library(
  ONNXRUNTIME_LIBRARY
  NAMES
    onnxruntime
  HINTS
    "${ONNXRUNTIME_ROOT}"
  PATH_SUFFIXES
    lib
    lib64
)
if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
  message(FATAL_ERROR "未找到 ONNX Runtime C++ SDK，请设置 ONNXRUNTIME_ROOT。")
endif()

add_library(
  object_detector
  SHARED
    src/yolo_detector.cpp
)
target_compile_features(
  object_detector
  PUBLIC
    cxx_std_17
)
target_compile_options(
  object_detector
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)
target_include_directories(
  object_detector
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_include_directories(
  object_detector
  SYSTEM PRIVATE
    "${ONNXRUNTIME_INCLUDE_DIR}"
)
target_link_libraries(
  object_detector
  PUBLIC
    opencv_core
  PRIVATE
    opencv_imgproc
    "${ONNXRUNTIME_LIBRARY}"
)
get_filename_component(
  ONNXRUNTIME_LIBRARY_DIR
  "${ONNXRUNTIME_LIBRARY}"
  DIRECTORY
)
set_target_properties(
  object_detector
  PROPERTIES
    INSTALL_RPATH
      "${ONNXRUNTIME_LIBRARY_DIR}"
)

install(
  TARGETS
    object_detector
  EXPORT
    export_object_detector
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
  DIRECTORY
    model/
  DESTINATION
    share/${PROJECT_NAME}/model
)
install(
  FILES
    README.md
  DESTINATION
    share/${PROJECT_NAME}
)

ament_export_targets(export_object_detector HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV)
ament_package()
