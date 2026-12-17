#pragma once

/** What the robot is doing, as reported by the GetState ROS 2 service and used to explain a rejected command.
 *
 * FSM states report it in every iteration under the datastore key below. A state that reports nothing counts as homing:
 * in the transition map, that is SVLR::InitialPose.
 */
enum class RobotState
{
  WaitingForStart,
  Ready,
  Moving,
  Homing
};

/** Datastore key of the RobotState, reset to Homing by MCSVLRController before each FSM iteration. */
inline constexpr auto ROBOT_STATE_KEY = "SVLR::RobotState";
