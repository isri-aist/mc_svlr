cmake_minimum_required(VERSION 3.1)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 11)

set(PROJECT_NAME MCSLVRController)
set(PROJECT_DESCRIPTION "MCSLVRController")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

# Check if the project is built inside mc_rtc
if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  svlr_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_subdirectory(src)

set(AROBASE "@")
configure_file(etc/MCSLVRController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/MCSLVRController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/MCSLVRController.yaml" DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")

