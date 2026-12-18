#include "MCSVLRController.h"

#include "CommandServer.h"

#include <mc_rtc/logging.h>
#include <mc_rtc_ros/ros.h>

#include <Eigen/Geometry>

#include <chrono>
#include <utility>

namespace
{

/** Why a command that no FSM state took was rejected. */
std::string rejectionReason(RobotState state)
{
  if(state == RobotState::WaitingForStart)
  {
    return "not started (a human must press 'Enable initial motion' in the mc_rtc GUI)";
  }
  if(state == RobotState::Homing)
  {
    return "homing (retry once the robot is ready)";
  }
  // Moving, or Ready because the running command ended in this same iteration
  return "busy (another command is running)";
}

} // namespace

std::string MCSVLRController::MotionBounds::describe() const
{
  return fmt::format("x in [{}, {}], y in [{}, {}], z in [{}, {}], in metres", min.x(), max.x(), min.y(), max.y(),
                     min.z(), max.z());
}

MCSVLRController::MCSVLRController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config)
{
  config("end_effector_frame", end_effector_frame_);
  if(!robot().hasFrame(end_effector_frame_))
  {
    mc_rtc::log::error_and_throw("[MCSVLRController] end_effector_frame \"{}\" does not exist on robot {}",
                                 end_effector_frame_, robot().name());
  }
  mc_rtc::log::info("[MCSVLRController] End-effector frame: {}", end_effector_frame_);

  if(config.has("motion_bounds"))
  {
    const auto bounds = config("motion_bounds");
    const Eigen::Vector3d min = bounds("min");
    const Eigen::Vector3d max = bounds("max");
    if(!(min.array() < max.array()).all())
    {
      mc_rtc::log::error_and_throw("[MCSVLRController] motion_bounds: every min must be below its max");
    }
    motion_bounds_ = MotionBounds{min, max};
    mc_rtc::log::info("[MCSVLRController] Motion bounds: {}", motion_bounds_->describe());
  }
  else
  {
    mc_rtc::log::warning("[MCSVLRController] No motion_bounds: commands from the ExecuteCommand ROS 2 action will be "
                         "rejected");
  }

  config("command_timeout", command_timeout_);
  if(!(command_timeout_ > 0))
  {
    mc_rtc::log::error_and_throw("[MCSVLRController] command_timeout must be positive");
  }
  mc_rtc::log::info("[MCSVLRController] Command time limit: {} s", command_timeout_);

  config("batch_idle_timeout", batch_idle_timeout_);
  if(!(batch_idle_timeout_ > 0))
  {
    mc_rtc::log::error_and_throw("[MCSVLRController] batch_idle_timeout must be positive");
  }
  mc_rtc::log::info("[MCSVLRController] An open batch ends after {} s without a command", batch_idle_timeout_);

  datastore().make<RobotState>(ROBOT_STATE_KEY, RobotState::Homing);

  ros_node_ = mc_rtc::ROSBridge::get_node_handle();

  if(!ros_node_)
  {
    mc_rtc::log::warning(
        "ROS node is unavailable, /current_pose will not be published and commands cannot be received");
  }
  else
  {
    pose_pub_ = ros_node_->create_publisher<geometry_msgs::msg::Pose>("/current_pose", 10);

    pose_thread_running_ = true;
    pose_thread_ = std::thread([this]() { posePublisherLoop(); });

    command_server_ = std::make_unique<CommandServer>();
  }

  mc_rtc::log::success("MCSVLRController init done");
}

MCSVLRController::~MCSVLRController()
{
  pose_thread_running_ = false;

  if(pose_thread_.joinable())
  {
    pose_thread_.join();
  }

  pose_pub_.reset();
  ros_node_.reset();
}

std::shared_ptr<Command> MCSVLRController::takeCommand()
{
  auto command = std::exchange(received_command_, nullptr);
  if(command && command->type() == Command::Type::SetGripper && !command->openingInRange())
  {
    command->finish(
        Command::Result::REJECTED,
        fmt::format("opening outside the range (0.0 closed to {} open, in metres)", Command::max_gripper_opening));
    return nullptr;
  }
  if(!command || command->type() != Command::Type::MoveTo)
  {
    return command;
  }
  if(!motion_bounds_)
  {
    command->finish(Command::Result::REJECTED,
                    "no motion bounds configured (set motion_bounds in the controller configuration)");
    return nullptr;
  }
  if(!motion_bounds_->contains(command->position()))
  {
    command->finish(Command::Result::REJECTED, "outside the motion bounds (" + motion_bounds_->describe() + ")");
    return nullptr;
  }
  return command;
}

void MCSVLRController::finishWhenHome(std::shared_ptr<Command> command)
{
  end_batch_command_ = std::move(command);
}

bool MCSVLRController::run()
{
  if(command_server_)
  {
    received_command_ = command_server_->receive();
  }

  // The FSM state reports what the robot is doing; a state that reports nothing is homing
  datastore().assign(ROBOT_STATE_KEY, RobotState::Homing);

  const bool result = mc_control::fsm::Controller::run();

  const RobotState robot_state = datastore().get<RobotState>(ROBOT_STATE_KEY);

  if(auto command = std::exchange(received_command_, nullptr))
  {
    command->finish(Command::Result::REJECTED, rejectionReason(robot_state));
  }

  if(end_batch_command_ && robot_state == RobotState::Ready)
  {
    mc_rtc::log::info("[MCSVLRController] The robot is home: the batch has ended");
    std::exchange(end_batch_command_, nullptr)->finish(Command::Result::REACHED);
  }

  if(pose_mutex_.try_lock())
  {
    const sva::PTransformd & X_0_ef = robot().frame(end_effector_frame_).position();

    const Eigen::Vector3d & translation = X_0_ef.translation();

    Eigen::Quaterniond orientation(X_0_ef.rotation());

    orientation.normalize();

    latest_pose_.position.x = translation.x();
    latest_pose_.position.y = translation.y();
    latest_pose_.position.z = translation.z();

    latest_pose_.orientation.x = orientation.x();
    latest_pose_.orientation.y = orientation.y();
    latest_pose_.orientation.z = orientation.z();
    latest_pose_.orientation.w = orientation.w();

    pose_ready_ = true;
    pose_mutex_.unlock();
  }

  if(command_server_)
  {
    command_server_->reportState(robot().frame(end_effector_frame_).position().translation(), robot_state);
  }

  return result;
}

void MCSVLRController::reset(const mc_control::ControllerResetData & reset_data)
{
  mc_control::fsm::Controller::reset(reset_data);
}

void MCSVLRController::posePublisherLoop()
{
  using namespace std::chrono_literals;

  while(pose_thread_running_)
  {
    if(pose_ready_ && pose_pub_)
    {
      geometry_msgs::msg::Pose pose;

      {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        pose = latest_pose_;
      }

      pose_pub_->publish(pose);
    }

    std::this_thread::sleep_for(50ms);
  }
}
