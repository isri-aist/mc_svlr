#include "SVLRAction.h"

#include "../MCSVLRController.h"
#include "std_msgs/Int16.h"
#include <chrono>
#include <mc_rtc/logging.h>
#include <ros/rate.h>
#include <std_msgs/Bool.h>

#include <Eigen/src/Geometry/Quaternion.h>
#include <SpaceVecAlg/PTransform.h>
#include <SpaceVecAlg/SpaceVecAlg>
#include <mc_rtc_ros/ros.h>
#include <mc_tasks/EndEffectorTask.h>
#include <memory>
#include <mutex>
#include <svlr_msgs/Actions.h>
#include <thread>

void SVLRAction::configure(const mc_rtc::Configuration &config) {
  config("actions_topic", actions_topic_);
  config("gripper_topic", gripper_topic_);

  mc_rtc::log::info("Configuring actions_topic {}", actions_topic_);

  config_.load(config);
}

void SVLRAction::start(mc_control::fsm::Controller &ctl_) {
  auto &ctl = static_cast<MCSVLRController &>(ctl_);
  nh = mc_rtc::ROSBridge::get_node_handle();

  if (nh == nullptr) {
    mc_rtc::log::error_and_throw(
        "Failed to get node handle, please run roscore");
  } else {
    actions_sub_ = nh->subscribe<svlr_msgs::Actions>(
        actions_topic_, 1, &SVLRAction::actionsCallback, this);
    gripper_cmd_pub = nh->advertise<std_msgs::Int16>(gripper_topic_, 10);
    end_of_actions_pub = nh->advertise<std_msgs::Bool>("/end_of_actions", 10);

    _ros_thread = std::thread([&] {
      while (ros::ok() && output().empty()) {
        ros::spinOnce();
      }
    });
  }

  if (!ctl.robot().hasFrame("wrist_3_link")) {
    ctl.robot().makeFrame(
        "robotiq_gripper", ctl.robot().frame("wrist_3_link"),
        sva::PTransformd(Eigen::Matrix3d::Identity(), {0.0, 0.0, 0.230}));
  }

  end_effector_task_ = std::make_shared<mc_tasks::EndEffectorTask>(
      ctl.robot().frame("wrist_3_link"), 1, 1000);
  end_effector_task_->positionTask->setGains(1, 30);
  end_effector_task_->orientationTask->setGains(1, 30);

  ctl.solver().addTask(end_effector_task_);

  action_counter_ = 0;
  running_actions_ = false;
  gripper_moved_ = true;

  mc_rtc::log::info("SVLRAction started");
}

bool SVLRAction::run(mc_control::fsm::Controller &ctl_) {
  auto &ctl = static_cast<MCSVLRController &>(ctl_);

  if (running_actions_) {
    if (action_counter_ < actions_.actions.size()) {
      std::unique_lock<std::mutex> lock(actions_mutex);

      if (gripper_moved_) {
        gripper_pose_w =
            geometryToPTransform(actions_.actions[action_counter_].pose);

        end_effector_task_->set_ef_pose(gripper_pose_w);
        gripper_moved_ = false;
      }

      if ((ctl.robot().frame("wrist_3_link").position().translation() -
           gripper_pose_w.translation())
              .norm() < 4e-3) {

        if (!gripper_thread_.joinable()) {
          gripper_thread_ = std::thread([this]() {
            gripper_cmd_pub.publish(
                actions_.actions[action_counter_].gripper_cmd);
            std::this_thread::sleep_for(std::chrono::milliseconds(1500));
            gripper_moved_ = true;
            action_counter_++;
          });
        } else {
          gripper_thread_.join();
        }

        mc_rtc::log::info("Gripper command: {}",
                          actions_.actions[action_counter_].gripper_cmd.data);

        mc_rtc::log::info("Moving to the next pose {}", action_counter_);
      }

    } else {
      running_actions_ = false;
      std::thread t([this]() {
        std_msgs::Bool msg;
        msg.data = !running_actions_;
        end_of_actions_pub.publish(msg);
      });
      t.join();
      output("ActionsDone");
      return true;
    }
  }

  return false;
}

void SVLRAction::teardown(mc_control::fsm::Controller &ctl_) {
  auto &ctl = static_cast<MCSVLRController &>(ctl_);
  running_actions_ = false;
  action_counter_ = 0;

  gripper_cmd_pub.shutdown();
  end_of_actions_pub.shutdown();
  actions_sub_.shutdown();
  ctl.solver().removeTask(end_effector_task_);

  if (_ros_thread.joinable()) {
    _ros_thread.join();
  }
}

void SVLRAction::actionsCallback(const svlr_msgs::ActionsConstPtr &msg) {

  if (!running_actions_) {
    std::unique_lock<std::mutex> lock(actions_mutex);
    actions_ = *msg;
    running_actions_ = true;

    std::cout << actions_ << std::endl;
  }
}

sva::PTransformd
SVLRAction::geometryToPTransform(const geometry_msgs::Pose &pose) {
  Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
  Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x,
                                 pose.orientation.y, pose.orientation.z);

  return sva::PTransformd(orientation, position);
}

EXPORT_SINGLE_STATE("SVLRAction", SVLRAction)
