cmake_minimum_required(VERSION 3.16)
project(object_bringup)

find_package(ament_cmake REQUIRED)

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
