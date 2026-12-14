cmake_minimum_required(VERSION 3.8)
project(mr_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Generates the Python and C++ code for these messages at build time.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Neighbor.msg"
  "msg/NeighborArray.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
