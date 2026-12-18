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
#include <utility>

void SVLRAction::configure(const mc_rtc::Configuration & config)
{
  config("actions_topic", actions_topic_);
  config("gripper_topic", gripper_topic_);
  config("frame", frame_);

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

  // Defaults to the controller's end_effector_frame (the flange); see etc/MCSVLRController.in.yaml for why.
  if(frame_.empty())
  {
    frame_ = ctl.end_effector_frame_;
  }
  else if(frame_ != ctl.end_effector_frame_)
  {
    mc_rtc::log::warning("[{}] frame \"{}\" differs from the controller end_effector_frame \"{}\" used for "
                         "/current_pose",
                         name(), frame_, ctl.end_effector_frame_);
  }
  if(!ctl.robot().hasFrame(frame_))
  {
    mc_rtc::log::error_and_throw("[{}] frame \"{}\" does not exist on robot {}", name(), frame_, ctl.robot().name());
  }

  end_effector_task_ = std::make_shared<mc_tasks::EndEffectorTask>(ctl.robot().frame(frame_), 1, 1000);
  end_effector_task_->positionTask->setGains(ctl.stiffness_, ctl.damping_);
  end_effector_task_->orientationTask->setGains(ctl.stiffness_, ctl.damping_);
  ctl.solver().addTask(end_effector_task_);

  action_counter_ = 0;
  running_actions_ = false;
  gripper_moved_ = true;
  batch_open_ = false;
  idle_time_ = 0.0;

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

  // Held by actionsCallback while it stores new actions: they run in the next iteration.
  std::unique_lock<std::mutex> lock(actions_mutex, std::try_to_lock);
  if(!lock)
  {
    ctl.datastore().assign(ROBOT_STATE_KEY, RobotState::Moving);
    return false;
  }

  if(!running_actions_)
  {
    command_ = ctl.takeCommand();
    if(command_ && command_->type() == Command::Type::EndBatch)
    {
      mc_rtc::log::info("[{}] The client ended the batch, going home", name());
      ctl.finishWhenHome(std::exchange(command_, nullptr));
      output("BatchDone");
      return true;
    }
    if(command_)
    {
      batch_open_ = true;
      running_actions_ = true;
      command_time_ = 0.0;
      if(command_->type() == Command::Type::SetGripper)
      {
        // The arm keeps its target. Published at once, as /end_of_actions is: publishing doesn't wait for subscribers.
        std_msgs::msg::Int16 gripper_command;
        gripper_command.data = command_->gripperRawPosition();
        mc_rtc::log::info("[{}] Gripper command: opening {} m, raw position {}", name(), command_->opening(),
                          gripper_command.data);
        gripper_cmd_pub->publish(gripper_command);
      }
      else
      {
        // Keep the current orientation
        gripper_pose_w = sva::PTransformd(ctl.robot().frame(frame_).position().rotation(), command_->position());
        end_effector_task_->set_ef_pose(gripper_pose_w);
      }
    }
  }

  if(command_)
  {
    runCommand(ctl);
  }
  else if(running_actions_)
  {
    if(action_counter_ < actions_.actions.size())
    {
      if(gripper_moved_)
      {
        gripper_pose_w = geometryToPTransform(actions_.actions[action_counter_].pose);
        end_effector_task_->set_ef_pose(gripper_pose_w);
        gripper_moved_ = false;
      }

      if(distanceToTarget(ctl) < position_tolerance_)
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

                  std::this_thread::sleep_for(std::chrono::duration<double>(gripper_move_time_));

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
    }
  }

  // Fallback for a client that disappeared without ending its batch. Batches of HTTP commands never open it: the bridge
  // ends them.
  if(running_actions_)
  {
    idle_time_ = 0.0;
  }
  else if(batch_open_)
  {
    idle_time_ += ctl.timeStep;
    if(idle_time_ >= ctl.batch_idle_timeout_)
    {
      mc_rtc::log::warning("[{}] No command for {} s: the batch has ended, going home", name(),
                           ctl.batch_idle_timeout_);
      output("BatchDone");
      return true;
    }
  }

  ctl.datastore().assign(ROBOT_STATE_KEY, running_actions_ ? RobotState::Moving : RobotState::Ready);
  return false;
}

double SVLRAction::distanceToTarget(const mc_control::fsm::Controller & ctl) const
{
  return (ctl.robot().frame(frame_).position().translation() - gripper_pose_w.translation()).norm();
}

void SVLRAction::runCommand(MCSVLRController & ctl)
{
  command_time_ += ctl.timeStep;
  if(command_->type() == Command::Type::SetGripper)
  {
    // Nothing reports where the fingers stopped: wait as the HTTP path does, so that the next command doesn't start
    // before the gripper has moved
    if(command_time_ >= gripper_move_time_)
    {
      endCommand(Command::Result::SENT);
    }
    return;
  }

  const double distance = distanceToTarget(ctl);
  command_->setRemainingDistance(distance);

  if(distance < position_tolerance_)
  {
    endCommand(Command::Result::REACHED);
  }
  else if(command_->cancelRequested())
  {
    holdPosition(ctl);
    endCommand(Command::Result::CANCELLED, "stopped by the client, the robot holds its position");
  }
  else if(command_time_ >= ctl.command_timeout_)
  {
    holdPosition(ctl);
    endCommand(Command::Result::TIMEOUT,
               fmt::format("the target was not reached within {} s, the robot holds its position (the target may be "
                           "out of reach)",
                           ctl.command_timeout_));
  }
}

void SVLRAction::holdPosition(const mc_control::fsm::Controller & ctl)
{
  gripper_pose_w = ctl.robot().frame(frame_).position();
  end_effector_task_->set_ef_pose(gripper_pose_w);
}

void SVLRAction::endCommand(const std::string & outcome, const std::string & reason)
{
  mc_rtc::log::info("[{}] Command ended: {}{}{}", name(), outcome, reason.empty() ? "" : ", ", reason);
  command_->finish(outcome, reason);
  command_.reset();
  running_actions_ = false;
}

void SVLRAction::teardown(mc_control::fsm::Controller & ctl_)
{
  if(command_ && command_->type() == Command::Type::SetGripper)
  {
    // Already published: the gripper moves anyway
    endCommand(Command::Result::SENT);
  }
  else if(command_)
  {
    command_->finish(Command::Result::CANCELLED, "the batch ended");
    command_.reset();
  }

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
  if(running_actions_)
  {
    return;
  }

  std::unique_lock<std::mutex> lock(actions_mutex);
  // The control loop may have started a command in the meantime
  if(!running_actions_)
  {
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
