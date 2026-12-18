#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/EndEffectorTask.h>
#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/string.hpp>
#include <svlr_msgs/msg/actions.hpp>
#include "std_msgs/msg/string.hpp"
#include <mc_rtc_ros/ros.h>
#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "../Command.h"

struct MCSVLRController;

struct SVLRAction : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  std::string actions_topic_;
  std::string gripper_topic_;
  // Controlled frame; empty means the controller's end_effector_frame
  std::string frame_;

  rclcpp::Subscription<svlr_msgs::msg::Actions>::SharedPtr actions_sub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr gripper_cmd_pub;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr end_of_actions_pub;
  rclcpp::Node::SharedPtr node_;
  void actionsCallback(const std::shared_ptr<const svlr_msgs::msg::Actions> msg);
  svlr_msgs::msg::Actions actions_;

  // void actionsCallback(const svlr_msgs::msg::Actions::SharedPtr &msg);
  std::thread _ros_thread;

  sva::PTransformd geometryToPTransform(const geometry_msgs::msg::Pose & pose);

  std::mutex actions_mutex;

  std::shared_ptr<mc_tasks::EndEffectorTask> end_effector_task_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr _executor;
  std::atomic<bool> running_actions_;
  std::atomic<bool> gripper_moved_;
  std::thread gripper_thread_;
  int action_counter_;

  // Running command from the ExecuteCommand ROS 2 action; null while actions_ runs
  std::shared_ptr<Command> command_;
  // Time since command_ started, in seconds
  double command_time_ = 0.0;
  // Whether a command from the ExecuteCommand ROS 2 action has run since this state started (the robot was home)
  bool batch_open_ = false;
  // Time since the last command ended, in seconds, counted while the batch is open
  double idle_time_ = 0.0;
  void runCommand(MCSVLRController & ctl);
  // Make the current position the target, so the robot stops where it is
  void holdPosition(const mc_control::fsm::Controller & ctl);
  void endCommand(const std::string & outcome, const std::string & reason = "");

  sva::PTransformd gripper_pose_w;
  double distanceToTarget(const mc_control::fsm::Controller & ctl) const;
  // A target is reached within this distance, in metres
  static constexpr double position_tolerance_ = 4e-3;
  // Time given to the gripper to move after its command is published, in seconds, before the next command or action
  // starts. Both paths use it: a SetGripper command ends as sent after it.
  static constexpr double gripper_move_time_ = 1.5;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr batch_done_sub_;
  std::atomic<bool> batch_done_{false};
  void batchDoneCallback(const std_msgs::msg::Bool::SharedPtr msg);
};
