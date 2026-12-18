#pragma once

#include <svlr_msgs/action/execute_command.hpp>

#include <Eigen/Core>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <string>

/** A command received through the ExecuteCommand ROS 2 action.
 *
 * Shared without locks: the control loop runs it, the ROS thread of CommandServer reports on it.
 */
class Command
{
public:
  using Result = svlr_msgs::action::ExecuteCommand::Result;

  enum class Type
  {
    /** Move the end-effector frame to position(). */
    MoveTo,
    /** End the batch: the robot goes home. */
    EndBatch,
    /** Set the gripper to opening(). The arm does not move. */
    SetGripper
  };

  /** Widest gripper opening, in metres: fully open. 0.0 is fully closed. */
  static constexpr double max_gripper_opening = 0.08;

  Command(Type type, const Eigen::Vector3d & position, double opening = 0.0)
  : type_(type), position_(position), opening_(opening)
  {
  }

  Type type() const
  {
    return type_;
  }

  /** MoveTo: target position of the end-effector frame, in the robot base frame. */
  const Eigen::Vector3d & position() const
  {
    return position_;
  }

  /** SetGripper: gripper opening, in metres, from 0.0 (closed) to max_gripper_opening (open). */
  double opening() const
  {
    return opening_;
  }

  /** SetGripper: whether opening() is in [0, max_gripper_opening]. False for NaN. */
  bool openingInRange() const
  {
    return opening_ >= 0.0 && opening_ <= max_gripper_opening;
  }

  /** SetGripper: raw Robotiq position for opening(), 0 open to 255 closed.
   *
   * The same conversion as the HTTP bridge (publish_action in scripts/svlr_bridge.py), operation for operation, so
   * that both paths send the same raw value for the same opening. std::nearbyint rounds half to even, as Python's
   * round() does.
   */
  int gripperRawPosition() const
  {
    const double ratio = std::clamp(opening_ / max_gripper_opening, 0.0, 1.0);
    return static_cast<int>(std::nearbyint(255 * (1.0 - ratio)));
  }

  /** Control loop: report the distance left to the target. */
  void setRemainingDistance(double distance)
  {
    remaining_distance_ = distance;
  }

  /** Control loop: end the command. Must be called exactly once, and by CommandServer only for a goal it never hands
   * over.
   *
   * \param outcome One of the constants of Result
   */
  void finish(const std::string & outcome, const std::string & reason = "")
  {
    outcome_ = outcome;
    reason_ = reason;
    finished_ = true;
  }

  /** ROS thread: ask the control loop to stop the command. It then holds its position and ends the command as
   * cancelled, unless the command ends otherwise first. */
  void requestCancel()
  {
    cancel_requested_ = true;
  }

  /** Control loop: whether the client asked to stop the command. */
  bool cancelRequested() const
  {
    return cancel_requested_;
  }

  /** ROS thread: distance left to the target, negative until the command starts. */
  double remainingDistance() const
  {
    return remaining_distance_;
  }

  /** ROS thread: outcome() and reason() may only be read once this is true. */
  bool finished() const
  {
    return finished_;
  }

  const std::string & outcome() const
  {
    return outcome_;
  }

  const std::string & reason() const
  {
    return reason_;
  }

private:
  const Type type_;
  const Eigen::Vector3d position_;
  const double opening_;
  std::atomic<double> remaining_distance_{-1.0};
  std::atomic<bool> cancel_requested_{false};
  std::string outcome_;
  std::string reason_;
  std::atomic<bool> finished_{false};
};
