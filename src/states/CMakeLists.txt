add_fsm_state_simple(MCSLVRController_Initial)
add_fsm_state_simple(MoveGripper)
target_link_libraries(MoveGripper
                      PUBLIC mc_rtc::mc_rtc_ros)

add_fsm_state_simple(SVLRAction)
target_link_libraries(SVLRAction
                      PUBLIC mc_rtc::mc_rtc_ros)

add_fsm_data_directory(data)
