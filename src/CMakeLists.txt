set(controller_SRC MCSVLRController.cpp CommandServer.cpp)

set(controller_HDR MCSVLRController.h Command.h CommandServer.h RobotState.h)

add_library(${PROJECT_NAME} SHARED ${controller_SRC} ${controller_HDR})
set_target_properties(${PROJECT_NAME} PROPERTIES COMPILE_FLAGS
                                                 "-DMCSVLRController_EXPORTS")
target_link_libraries(${PROJECT_NAME} mc_rtc::mc_control_fsm mc_rtc::mc_rtc_ros)

ament_target_dependencies(${PROJECT_NAME} rclcpp rclcpp_action geometry_msgs
                          svlr_msgs)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION "${MC_RTC_LIBDIR}"
  LIBRARY DESTINATION "${MC_RTC_LIBDIR}"
  RUNTIME DESTINATION bin)

add_controller(${PROJECT_NAME}_controller lib.cpp "")
target_link_libraries(${PROJECT_NAME}_controller PUBLIC ${PROJECT_NAME})

add_subdirectory(states)
