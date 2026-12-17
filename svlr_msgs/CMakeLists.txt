cmake_minimum_required(VERSION 3.10)
project(svlr_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/Action.msg"
  "msg/Actions.msg"
  "action/ExecuteCommand.action"
  "srv/GetState.srv"
  DEPENDENCIES
  std_msgs
  geometry_msgs
  builtin_interfaces)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
