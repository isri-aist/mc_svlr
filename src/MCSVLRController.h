#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mc_control/fsm/Controller.h>

#include "api.h"

#include <atomic>
#include <mutex>
#include <thread>

struct MCSVLRController_DLLAPI MCSVLRController : public mc_control::fsm::Controller
{
  MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  ~MCSVLRController() override;

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  float stiffness_ = 50.0;
  float damping_ = 100.0;

private:
  void posePublisherLoop();

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;

  geometry_msgs::msg::Pose latest_pose_;
  std::mutex pose_mutex_;
  std::atomic<bool> pose_ready_{false};
  std::atomic<bool> pose_thread_running_{false};
  std::thread pose_thread_;
};
