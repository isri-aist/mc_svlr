#include "MCSVLRController.h"

#include "CommandServer.h"

#include <mc_rtc/logging.h>
#include <mc_rtc_ros/ros.h>

#include <Eigen/Geometry>

#include <chrono>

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

bool MCSVLRController::run()
{
  if(command_server_)
  {
    received_command_ = command_server_->receive();
  }

  const bool result = mc_control::fsm::Controller::run();

  if(auto command = takeCommand())
  {
    command->finish(Command::Result::REJECTED, "the controller is not ready for a command");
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
