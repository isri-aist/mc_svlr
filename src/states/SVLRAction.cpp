#include "SVLRAction.h"

#include "../MCSVLRController.h"
#include "svlr_msgs/msg/actions.hpp"

#include <mc_rtc/logging.h>
#include <mc_tasks/EndEffectorTask.h>
#include <SpaceVecAlg/PTransform.h>
#include <SpaceVecAlg/SpaceVecAlg>

#include <memory>
#include <mutex>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <thread>

void SVLRAction::configure(const mc_rtc::Configuration & config)
{
  config("actions_topic", actions_topic_);
  config("gripper_topic", gripper_topic_);

  mc_rtc::log::info("Configuring actions_topic {}", actions_topic_);

  config_.load(config);
}

void SVLRAction::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSVLRController &>(ctl_);
  node_ = mc_rtc::ROSBridge::get_node_handle();

  // TODO: remove ROS1 residual
  if(!node_)
  {
    mc_rtc::log::error_and_throw("Failed to get node handle, please run roscore");
  }

  actions_sub_ = node_->create_subscription<svlr_msgs::msg::Actions>(
      actions_topic_, 10, std::bind(&SVLRAction::actionsCallback, this, std::placeholders::_1));

  gripper_cmd_pub = node_->create_publisher<std_msgs::msg::Int16>(gripper_topic_, 10);
  end_of_actions_pub = node_->create_publisher<std_msgs::msg::Bool>("/end_of_actions", 10);

  batch_done_ = false;
  batch_done_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/svlr/batch_done", 10, std::bind(&SVLRAction::batchDoneCallback, this, std::placeholders::_1));

  _executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  _executor->add_node(node_);
  _ros_thread = std::thread(
      [this]()
      {
        while(rclcpp::ok() && output().empty())
        {
          _executor->spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
      });

  // TODO: which frame should be control ? `wrist_3_link` or `robotiq_gripper`
  if(!ctl.robot().hasFrame("wrist_3_link"))
  {
    ctl.robot().makeFrame("robotiq_gripper", ctl.robot().frame("wrist_3_link"),
                          sva::PTransformd(Eigen::Matrix3d::Identity(), {0.0, 0.0, 0.230}));
  }

  end_effector_task_ = std::make_shared<mc_tasks::EndEffectorTask>(ctl.robot().frame("wrist_3_link"), 1, 1000);
  end_effector_task_->positionTask->setGains(ctl.stiffness_, ctl.damping_);
  end_effector_task_->orientationTask->setGains(ctl.stiffness_, ctl.damping_);
  ctl.solver().addTask(end_effector_task_);

  action_counter_ = 0;
  running_actions_ = false;
  gripper_moved_ = true;

  mc_rtc::log::info("SVLRAction started");
}

bool SVLRAction::run(mc_control::fsm::Controller & ctl_)
{
  if(batch_done_)
  {
    batch_done_ = false;
    output("BatchDone");
    return true;
  }

  auto & ctl = static_cast<MCSVLRController &>(ctl_);

  if(running_actions_)
  {
    std::unique_lock<std::mutex> lock(actions_mutex);
    if(action_counter_ < actions_.actions.size())
    {
      if(gripper_moved_)
      {
        gripper_pose_w = geometryToPTransform(actions_.actions[action_counter_].pose);
        end_effector_task_->set_ef_pose(gripper_pose_w);
        gripper_moved_ = false;
      }

      if((ctl.robot().frame("wrist_3_link").position().translation() - gripper_pose_w.translation()).norm() < 4e-3)
      {
        const auto currentIndex = action_counter_;
        const auto gripperCommand = actions_.actions.at(currentIndex).gripper_cmd;

        if(gripperCommand.data >= 0)
        {
          if(!gripper_thread_.joinable())
          {
            mc_rtc::log::info("Gripper command: {}", gripperCommand.data);

            gripper_thread_ = std::thread(
                [this, gripperCommand]()
                {
                  gripper_cmd_pub->publish(gripperCommand);

                  std::this_thread::sleep_for(std::chrono::milliseconds(1500));

                  gripper_moved_ = true;
                  action_counter_++;
                });
          }
          else
          {
            gripper_thread_.join();
          }
        }
        else
        {
          // Pose-only action: no gripper thread.
          gripper_moved_ = true;
          action_counter_++;
        }
      }
    }
    else
    {
      std_msgs::msg::Bool msg;
      msg.data = true;
      end_of_actions_pub->publish(msg);

      actions_.actions.clear();
      action_counter_ = 0;
      running_actions_ = false;
      gripper_moved_ = true;

      mc_rtc::log::info("Low-level action complete; waiting for next action");

      return false;
    }
  }

  return false;
}

void SVLRAction::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSVLRController &>(ctl_);
  running_actions_ = false;
  action_counter_ = 0;

  if(gripper_thread_.joinable())
  {
    gripper_thread_.join();
  }

  gripper_cmd_pub.reset();
  end_of_actions_pub.reset();
  actions_sub_.reset();

  batch_done_sub_.reset();
  batch_done_ = false;

  ctl.solver().removeTask(end_effector_task_);

  if(_ros_thread.joinable())
  {
    _ros_thread.join();
  }

  if(_executor && node_)
  {
    _executor->remove_node(node_);
  }
}

void SVLRAction::actionsCallback(const std::shared_ptr<const svlr_msgs::msg::Actions> msg)
{
  if(!running_actions_)
  {
    std::unique_lock<std::mutex> lock(actions_mutex);
    actions_ = *msg;
    running_actions_ = true;
  }
}

void SVLRAction::batchDoneCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if(msg->data)
  {
    batch_done_ = true;
  }
}

sva::PTransformd SVLRAction::geometryToPTransform(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  Eigen::Vector3d p(pose.position.x, pose.position.y, pose.position.z);
  return sva::PTransformd(q, p);
}

EXPORT_SINGLE_STATE("SVLRAction", SVLRAction)
