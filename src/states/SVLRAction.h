#pragma once

#include "std_msgs/msg/string.hpp"
#include <atomic>
#include <condition_variable>
#include <mc_rtc_ros/ros.h>
#include <rclcpp/rclcpp.hpp>
#include <svlr_msgs/msg/actions.hpp>
#include <mc_control/fsm/State.h>
#include <mc_tasks/EndEffectorTask.h>
#include <thread>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int16.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose.hpp>

struct SVLRAction : mc_control::fsm::State {
  void configure(const mc_rtc::Configuration &config) override;

  void start(mc_control::fsm::Controller &ctl) override;

  bool run(mc_control::fsm::Controller &ctl) override;

  void teardown(mc_control::fsm::Controller &ctl) override;

private:
  double frequency_ = 40.0;
  double time_step_; // time step derived from frequency
  double counter_;
  double end_of_actions_counter_;
  double z_max_;
  double z_min_;
  double dt_;
  bool wall_timer_started_;
  std_msgs::msg::Bool msg;
  std::string actions_topic_;
  std::string gripper_topic_;

  rclcpp::Subscription<svlr_msgs::msg::Actions>::SharedPtr actions_sub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr gripper_cmd_pub;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr end_of_actions_pub;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr current_pos_pub;
  rclcpp::Node::SharedPtr node_;
  void actionsCallback(const std::shared_ptr<const svlr_msgs::msg::Actions> msg);
  svlr_msgs::msg::Actions actions_;

  void gripperThreadFunction();

  sva::PTransformd target_pose_;

  // void actionsCallback(const svlr_msgs::msg::Actions::SharedPtr &msg);
  

  sva::PTransformd geometryToPTransform(const geometry_msgs::msg::Pose &pose);
  geometry_msgs::msg::Pose pTransformToGeometry(const sva::PTransformd &pose);

  std::mutex actions_mutex_;
  std::atomic<bool> running_actions_; // Becomes true when the first action is received
  std::atomic<bool> robot_finished_moving_; // Becomes true when the robot reached the target pose and gripper action is done
  std::atomic<bool> gripper_idle_; // Becomes true when the gripper action is done
  std::atomic<bool> actions_done_; // Becomes true when no actions are received for a certain time
  std::atomic<bool> ros_thread_running_; // Becomes true when the ROS thread is running
  std::atomic<bool> new_target_; // Becomes true when a new target pose is received
  std::atomic<bool> end_of_actions_sent_; // Becomes true when the end of actions message is sent

  std::thread gripper_thread_;
  std::thread _ros_thread;

  std_msgs::msg::Int16 last_gripper_cmd_;

  rclcpp::TimerBase::SharedPtr wall_timer_;
  std::chrono::steady_clock::time_point last_action_time_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> _executor;
  
  


  sva::PTransformd gripper_pose_w;
};
