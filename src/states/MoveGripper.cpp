#include "MoveGripper.h"

#include "../MCSVLRController.h"
#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/NumberInput.h>
#include <mc_rtc/gui/NumberSlider.h>
#include <mc_rtc_ros/ros.h>
#include <std_msgs/Int16.h>

void MoveGripper::configure(const mc_rtc::Configuration &config) {
  config("topic", topic_);

  config_.load(config);
}

void MoveGripper::start(mc_control::fsm::Controller &ctl_) {
  auto &ctl = static_cast<MCSVLRController &>(ctl_);
  nh = mc_rtc::ROSBridge::get_node_handle();
  cmd_pub_ = nh->advertise<std_msgs::Int16>(topic_, 1000);

  ctl.gui()->addElement({"SVLR", "MoveGripper"},
                        mc_rtc::gui::Button("Start gripper control", [&]() {
                          running_ = true;
                          pub_thread_ = std::thread([this]() {
                            while (running_) {
                              std_msgs::Int16 cmd;
                              cmd.data = opening_cmd_;
                              cmd_pub_.publish(cmd);
                              std::this_thread::sleep_for(
                                  std::chrono::milliseconds(100));
                            }
                          });
                        }));

  ctl.gui()->addElement({"SVLR", "MoveGripper"},
                        mc_rtc::gui::Button("Stop gripper control", [&]() {
                          running_ = false;
                          output("StopGripper");
                        }));

  ctl.gui()->addElement(
      {"SVLR", "MoveGripper"},
      mc_rtc::gui::NumberInput("Opening [0-255]", opening_cmd_));
}

bool MoveGripper::run(mc_control::fsm::Controller &ctl_) {
  auto &ctl = static_cast<MCSVLRController &>(ctl_);

  if (!output().empty())
    return true;

  return false;
}

void MoveGripper::teardown(mc_control::fsm::Controller &ctl_) {
  auto &ctl = static_cast<MCSVLRController &>(ctl_);
  if (pub_thread_.joinable())
    pub_thread_.join();
  cmd_pub_.shutdown();
  ctl.gui()->removeCategory({"SVLR", "MoveGripper"});
  ctl.gui()->removeElement({"SVLR", "MoveGripper"}, "Start gripper control");
  ctl.gui()->removeElement({"SVLR", "MoveGripper"}, "Stop gripper control");
  running_ = false;
}

EXPORT_SINGLE_STATE("MoveGripper", MoveGripper)
