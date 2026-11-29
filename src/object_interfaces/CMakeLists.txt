cmake_minimum_required(VERSION 3.8)
project(object_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/Object.msg"
  "msg/ObjectArray.msg"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

install(
  FILES
    README.md
  DESTINATION
    share/${PROJECT_NAME}
)

ament_package()
