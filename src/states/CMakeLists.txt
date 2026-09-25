add_fsm_state_simple(WaitForStart)

add_fsm_state_simple(MoveGripper)
target_link_libraries(MoveGripper PUBLIC mc_rtc::mc_rtc_ros ${ament_LIBRARIES}
                                         ${svlr_msgs_LIBRARIES})

target_include_directories(MoveGripper PUBLIC ${svlr_msgs_INCLUDE_DIRS})

add_fsm_state_simple(SVLRAction)
target_link_libraries(
  SVLRAction PUBLIC mc_rtc::mc_rtc_ros ${ament_LIBRARIES}
                    ${svlr_msgs_LIBRARIES} ${geometry_msgs_LIBRARIES})
target_include_directories(SVLRAction PUBLIC ${svlr_msgs_INCLUDE_DIRS}
                                             ${geometry_msgs_INCLUDE_DIRS})

add_fsm_data_directory(data)
