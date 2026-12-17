#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mc_control/fsm/Controller.h>

#include "Command.h"
#include "api.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

class CommandServer;

struct MCSVLRController_DLLAPI MCSVLRController : public mc_control::fsm::Controller
{
  MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  ~MCSVLRController() override;

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Take the command received in this iteration, or nullptr. The caller must finish it.
   *
   * For the FSM state that executes commands: a command that no state takes is rejected at the end of the iteration.
   */
  std::shared_ptr<Command> takeCommand()
  {
    return std::exchange(received_command_, nullptr);
  }

  float stiffness_ = 75.0;
  float damping_ = 100.0;

  /** Frame commanded by SVLRAction and reported on /current_pose (`end_effector_frame` in the controller YAML). */
  std::string end_effector_frame_ = "wrist_3_link";

private:
  void posePublisherLoop();

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr pose_pub_;

  geometry_msgs::msg::Pose latest_pose_;
  std::mutex pose_mutex_;
  std::atomic<bool> pose_ready_{false};
  std::atomic<bool> pose_thread_running_{false};
  std::thread pose_thread_;

  std::unique_ptr<CommandServer> command_server_;
  std::shared_ptr<Command> received_command_;
};
