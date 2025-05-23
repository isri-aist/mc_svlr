add_fsm_state_simple(MoveGripper)
target_link_libraries(MoveGripper
                      PUBLIC mc_rtc::mc_rtc_ros ${ament_LIBRARIES} ${svlr_msgs_LIBARIES})
target_include_directories(MoveGripper PUBLIC ${svlr_msgs_INCLUDE_DIRS} ${std_msgs_INCLUDE_DIRS})

add_fsm_state_simple(SVLRAction)
target_link_libraries(SVLRAction
                      PUBLIC mc_rtc::mc_rtc_ros ${ament_LIBRARIES} ${svlr_msgs_LIBARIES})
target_include_directories(SVLRAction PUBLIC ${svlr_msgs_INCLUDE_DIRS} ${std_msgs_INCLUDE_DIRS})

add_fsm_data_directory(data)
