#pragma once

#include "Command.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

/** Serves the ExecuteCommand ROS 2 action on its own node and executor thread.
 *
 * Every goal is accepted and handed to the control loop as a Command. The ROS thread then polls the command to publish
 * its feedback and its result, so the control loop never calls ROS.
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

private:
  using ExecuteCommand = svlr_msgs::action::ExecuteCommand;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteCommand>;

  struct ActiveGoal
  {
    std::shared_ptr<GoalHandle> handle;
    std::shared_ptr<Command> command;
  };

  void acceptGoal(const std::shared_ptr<GoalHandle> & handle);

  void publishUpdates();

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<ExecuteCommand>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr update_timer_;

  // Only used by the ROS thread
  std::vector<ActiveGoal> active_goals_;

  std::mutex received_mutex_;
  std::deque<std::shared_ptr<Command>> received_;

  std::atomic<bool> running_{true};
  std::thread ros_thread_;
};
