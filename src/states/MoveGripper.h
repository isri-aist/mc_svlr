#pragma once

#include <mc_control/fsm/State.h>
#include <std_msgs/msg/int16.hpp>
#include <svlr_msgs/msg/actions.hpp>
#include <mc_rtc_ros/ros.h>
#include <rclcpp/rclcpp.hpp>
#include <thread>

struct MoveGripper : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr cmd_pub_;
  std::shared_ptr<rclcpp::Node> node_;

  std::thread pub_thread_;

  std::string topic_;
  double opening_cmd_{};

  bool running_{false};
};
