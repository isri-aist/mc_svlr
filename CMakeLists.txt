cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 11)

set(PROJECT_NAME MCSVLRController)
set(PROJECT_DESCRIPTION "MCSVLRController")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

# Check if the project is built inside mc_rtc
if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

message("=========== ROS_VERSION : $ENV{ROS_VERSION}")
if($ENV{ROS_VERSION} EQUAL 1)
  message(FATAL_ERROR "ROS 1 is not supported by this plugin")
elseif($ENV{ROS_VERSION} EQUAL 2)
  set(ROS_VERSION 2)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(svlr_msgs REQUIRED)

  # find_package(ament_cmake REQUIRED COMPONENTS
  #   rclcpp
  #   # std_msgs
  #   geometry_msgs
  #   # svlr_msgs
  # )

  # find_package(svlr_msgs REQUIRED)
  # find_package(std_msgs REQUIRED)
  # if(NOT svlr_msgs_FOUND)
  #   message(FATAL_ERROR "svlr_msgs not found")
  # else()
  #   message(STATUS "svlr_msgs found")
  #   message(STATUS "svlr_msgs_INCLUDE_DIRS: ${svlr_msgs_INCLUDE_DIRS}")
  # endif()


  include_directories(include)
else()
  message(FATAL_ERROR "Unknown ROS version: $ENV{ROS_VERSION}")
endif()

add_subdirectory(src)

set(AROBASE "@")
configure_file(etc/MCSVLRController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/MCSVLRController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/MCSVLRController.yaml" DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")

