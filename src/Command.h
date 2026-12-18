#pragma once

#include <svlr_msgs/action/execute_command.hpp>

#include <Eigen/Core>

#include <atomic>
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
    EndBatch
  };

  Command(Type type, const Eigen::Vector3d & position) : type_(type), position_(position) {}

  Type type() const
  {
    return type_;
  }

  /** MoveTo: target position of the end-effector frame, in the robot base frame. */
  const Eigen::Vector3d & position() const
  {
    return position_;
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
  std::atomic<double> remaining_distance_{-1.0};
  std::atomic<bool> cancel_requested_{false};
  std::string outcome_;
  std::string reason_;
  std::atomic<bool> finished_{false};
};
