#pragma once

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mc_control/fsm/Controller.h>

#include "Command.h"
#include "RobotState.h"
#include "api.h"

#include <Eigen/Core>

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

class CommandServer;

struct MCSVLRController_DLLAPI MCSVLRController : public mc_control::fsm::Controller
{
  MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  ~MCSVLRController() override;

  bool run() override;

  void reset(const mc_control::ControllerResetData & reset_data) override;

  /** Take the command received in this iteration, or nullptr. The caller must finish it.
   *
   * For the FSM state that executes commands, when it is ready for one. A MoveTo command outside the motion bounds, or
   * any MoveTo command when no motion bounds are configured, is rejected here and not returned, and so is a SetGripper
   * command whose opening is out of range. A command that no state takes is rejected at the end of the iteration, with
   * a reason that depends on the reported RobotState.
   */
  std::shared_ptr<Command> takeCommand();

  /** For the FSM state that executes commands, when it takes an EndBatch command and sends the robot home. The command
   * ends as reached once an FSM state reports RobotState::Ready again, that is once the robot is home. */
  void finishWhenHome(std::shared_ptr<Command> command);

  float stiffness_ = 75.0;
  float damping_ = 100.0;

  /** Frame commanded by SVLRAction and reported on /current_pose (`end_effector_frame` in the controller YAML). */
  std::string end_effector_frame_ = "wrist_3_link";

  /** Time limit of a command from the ExecuteCommand ROS 2 action, in seconds (`command_timeout` in the controller
   * YAML). When it runs out, the robot holds its position and the command ends as timeout. */
  double command_timeout_ = 30.0;

  /** Time after which the robot goes home by itself, in seconds, if no command from the ExecuteCommand ROS 2 action has
   * run in an open batch (`batch_idle_timeout` in the controller YAML). The time does not count while a command runs.
   */
  double batch_idle_timeout_ = 60.0;

private:
  /** Box that the target of every command from the ExecuteCommand ROS 2 action must lie in (`motion_bounds` in the
   * controller YAML). Commands from the HTTP path are not checked. */
  struct MotionBounds
  {
    Eigen::Vector3d min;
    Eigen::Vector3d max;

    /** False for NaN coordinates too. */
    bool contains(const Eigen::Vector3d & position) const
    {
      return (position.array() >= min.array()).all() && (position.array() <= max.array()).all();
    }

    /** For logs and rejection reasons. */
    std::string describe() const;
  };

  std::optional<MotionBounds> motion_bounds_;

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
  // EndBatch command waiting for the robot to be home
  std::shared_ptr<Command> end_batch_command_;
};
