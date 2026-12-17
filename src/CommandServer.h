#pragma once

#include "Command.h"
#include "RobotState.h"

#include <svlr_msgs/srv/get_state.hpp>

#include <Eigen/Core>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

/** Serves the ExecuteCommand ROS 2 action and the GetState ROS 2 service on its own node and executor thread.
 *
 * Every goal is accepted and handed to the control loop as a Command. The ROS thread then polls the command to publish
 * its feedback and its result, so the control loop never calls ROS. A cancel request is accepted and passed on to the
 * command; the goal ends as canceled only if the control loop then ends the command as cancelled. GetState answers from
 * the last state the control loop reported.
 */
class CommandServer
{
public:
  CommandServer();

  ~CommandServer();

  CommandServer(const CommandServer &) = delete;
  CommandServer & operator=(const CommandServer &) = delete;

  /** Next received command, or nullptr. Never blocks: called by the control loop, which must finish the command. */
  std::shared_ptr<Command> receive();

  /** Control loop: report the end-effector position and the robot state, for GetState. Never blocks. */
  void reportState(const Eigen::Vector3d & position, RobotState state);

private:
  using ExecuteCommand = svlr_msgs::action::ExecuteCommand;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteCommand>;

  struct ActiveGoal
  {
    std::shared_ptr<GoalHandle> handle;
    std::shared_ptr<Command> command;
  };

  void acceptGoal(const std::shared_ptr<GoalHandle> & handle);

  rclcpp_action::CancelResponse cancelGoal(const std::shared_ptr<GoalHandle> & handle);

  void publishUpdates();

  void answerGetState(const std::shared_ptr<svlr_msgs::srv::GetState::Response> & response);

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<ExecuteCommand>::SharedPtr server_;
  rclcpp::Service<svlr_msgs::srv::GetState>::SharedPtr get_state_service_;
  rclcpp::TimerBase::SharedPtr update_timer_;

  // Only used by the ROS thread
  std::vector<ActiveGoal> active_goals_;

  std::mutex received_mutex_;
  std::deque<std::shared_ptr<Command>> received_;

  std::mutex state_mutex_;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  RobotState state_ = RobotState::WaitingForStart;

  std::atomic<bool> running_{true};
  std::thread ros_thread_;
};
