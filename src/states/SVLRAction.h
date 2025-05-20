#pragma once

#include <ros/publisher.h>
#include <ros/ros.h>
#include <svlr_msgs/Actions.h>

#include <mc_control/fsm/State.h>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/EndEffectorTask.h>
#include <thread>

struct SVLRAction : mc_control::fsm::State {
  void configure(const mc_rtc::Configuration &config) override;

  void start(mc_control::fsm::Controller &ctl) override;

  bool run(mc_control::fsm::Controller &ctl) override;

  void teardown(mc_control::fsm::Controller &ctl) override;

private:
  std::string actions_topic_;
  std::string gripper_topic_;

  ros::Subscriber actions_sub_;
  ros::Publisher gripper_cmd_pub;
  ros::Publisher end_of_actions_pub;
  std::shared_ptr<ros::NodeHandle> nh;
  void actionsCallback(const svlr_msgs::ActionsConstPtr &msg);
  std::thread _ros_thread;

  sva::PTransformd geometryToPTransform(const geometry_msgs::Pose &pose);

  svlr_msgs::Actions actions_;
  std::mutex actions_mutex;

  std::shared_ptr<mc_tasks::EndEffectorTask> end_effector_task_;

  std::atomic<bool> running_actions_;
  std::atomic<bool> gripper_moved_;
  std::thread gripper_thread_;
  int action_counter_;

  sva::PTransformd gripper_pose_w;
};
