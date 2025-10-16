#include "SVLRAction.h"

#include "../MCSVLRController.h"
#include "svlr_msgs/msg/actions.hpp"

#include <chrono>
#include <mc_rtc/logging.h>
#include <Eigen/src/Geometry/Quaternion.h>
#include <SpaceVecAlg/PTransform.h>
#include <SpaceVecAlg/SpaceVecAlg>
// #include <mc_tasks/EndEffectorTask.h>



#include <memory>
#include <mutex>
#include <thread>
#include <rclcpp/executors/single_threaded_executor.hpp>

void SVLRAction::configure(const mc_rtc::Configuration & config)
{
  config("actions_topic", actions_topic_);
  config("gripper_topic", gripper_topic_);

  mc_rtc::log::info("SVLRAction Configuring actions_topic {}", actions_topic_);

  config_.load(config);
}

void SVLRAction::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSVLRController &>(ctl_);
  node_ = mc_rtc::ROSBridge::get_node_handle();

  if (!node_) {
    mc_rtc::log::error_and_throw("SVLRAction Failed to get node handle, please run roscore");
  }

  actions_sub_ = node_->create_subscription<svlr_msgs::msg::Actions>(
    actions_topic_, 10,
    std::bind(&SVLRAction::actionsCallback, this, std::placeholders::_1));
  
  gripper_cmd_pub = node_->create_publisher<std_msgs::msg::Int16>(gripper_topic_, 10);
  end_of_actions_pub = node_->create_publisher<std_msgs::msg::Bool>("/end_of_actions", 10);
  current_pos_pub = node_->create_publisher<geometry_msgs::msg::Pose>("/current_pose", 10);

  _executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  _executor->add_node(node_);

  ros_thread_running_.store(true);
  _ros_thread = std::thread([this]() {
  while (rclcpp::ok() && ros_thread_running_.load()) {
    _executor->spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
});

  if (!ctl.robot().hasFrame("wrist_3_link")) {
    ctl.robot().makeFrame(
      "robotiq_gripper", ctl.robot().frame("wrist_3_link"),
      sva::PTransformd(Eigen::Matrix3d::Identity(), {0.0, 0.0, 0.230}));
  }

  ctl.compEETask = std::make_shared<mc_tasks::CompliantEndEffectorTask>("wrist_3_link", ctl.robots(), ctl.robot().robotIndex(), 1.0, 10000.0);

  ctl.compEETask->positionTask->setGains(ctl.stiffness_, ctl.damping_);
  ctl.compEETask->orientationTask->setGains(ctl.stiffness_, ctl.damping_);
  ctl.solver().addTask(ctl.compEETask);

  running_actions_.store(false);
  robot_finished_moving_.store(true);
  actions_done_.store(false);
  gripper_idle_.store(true);
  new_target_.store(false);
  end_of_actions_sent_.store(true);

  wall_timer_started_ = false;
  time_step_ = 1.0 / frequency_;

  msg.data = false;
  counter_ = 0.0;
  dt_ = ctl.timeStep;
  z_max_ = 0.47;
  z_min_ = 0.07;
  mc_rtc::log::info("SVLRAction started");
}

bool SVLRAction::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSVLRController &>(ctl_);
  if (running_actions_.load()) 
  {
    counter_ += dt_;
    auto gripper_pose_w = ctl.realRobot().bodyPosW("wrist_3_link");
    // auto current_pose = gripper_pose_w.translation();
    if(counter_ > time_step_)
    {
      counter_ = 0.0;
      current_pos_pub->publish(pTransformToGeometry(gripper_pose_w));
    }
     {
      std::lock_guard<std::mutex> lock(actions_mutex_);
      if (gripper_pose_w != target_pose_ && gripper_idle_.load()) 
      {
        //print x, y, z of the target pose
        // mc_rtc::log::info("SVLRAction Moving to target pose: x: {}, y: {}, z: {}", target_pose_.translation().x(), target_pose_.translation().y(), target_pose_.translation().z());
        if(target_pose_.translation().z() > z_max_)
        {
          target_pose_.translation().z() = z_max_;
        }
        else if(target_pose_.translation().z() < z_min_)
        {
          target_pose_.translation().z() = z_min_;
        }
        msg.data = false;
        gripper_pose_w = target_pose_;
        // Print x, y, z of the target pose
        mc_rtc::log::info("SVLRAction Moving to target pose: x: {}, y: {}, z: {}", gripper_pose_w.translation().x(), gripper_pose_w.translation().y(), gripper_pose_w.translation().z());
        ctl.compEETask->set_ef_pose(gripper_pose_w);
        new_target_.store(true);
        robot_finished_moving_.store(false);
        // mc_rtc::log::info("SVLRAction New target pose received");
      }
    }

    // position reached?
    if ((ctl.robot().frame("wrist_3_link").position().translation() - gripper_pose_w.translation()).norm() < 4e-2 && new_target_.load() && !robot_finished_moving_.load() && gripper_idle_.load())
    {
      new_target_.store(false);
      end_of_actions_sent_.store(false);
      // make sure we only start gripper thread once per arrival
      if (!gripper_thread_.joinable()) 
      {
        // Launch a non-blocking gripper thread; do not join here.
        // We'll join it in teardown if still joinable.
        gripper_thread_ = std::thread([this]() 
        {
          gripperThreadFunction();
        });
        // do not join here - let gripper thread finish in background, we'll join later in teardown
      }
      else 
      {
          gripper_thread_.join();
      }
    }

    {
      std::lock_guard<std::mutex> lock(actions_mutex_);
      if (robot_finished_moving_.load() && !new_target_.load() && !end_of_actions_sent_.load())
      {
        mc_rtc::log::info("SVLRAction Action completed, waiting for the next one...");
        msg.data = true;
        end_of_actions_pub->publish(msg);
        end_of_actions_sent_.store(true);
      }
    }

    if (actions_done_.load()) 
    {
      mc_rtc::log::info("SVLRAction No actions received after timeout, going back to initial position...");
      running_actions_.store(false);
      msg.data = true;
      end_of_actions_pub->publish(msg);
      end_of_actions_sent_.store(true);
      output("ActionsDone");
      return true;
    }
  }

  return false;
}

void SVLRAction::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<MCSVLRController &>(ctl_);
  // // stop control flags
  // running_actions_.store(false);

  // // stop ROS thread loop, remove node from executor, then join
  // ros_thread_running_.store(false);
  // if (_executor && node_) {
  //   _executor->remove_node(node_);
  // }
  // if (_ros_thread.joinable()) {
  //   _ros_thread.join();
  // }

  // // reset publishers/subscribers (after threads joined)
  // gripper_cmd_pub.reset();
  // end_of_actions_pub.reset();
  // actions_sub_.reset();
  // wall_timer_.reset();

  running_actions_.store(false);
  ros_thread_running_.store(false);

  if (wall_timer_) {
    wall_timer_->cancel();
  }

  if (_executor) {
    _executor->cancel();
  }

  if (_ros_thread.joinable()) {
    _ros_thread.join();
  }

  if (_executor && node_) {
    _executor->remove_node(node_);
  }

  if (gripper_thread_.joinable()) {
    gripper_thread_.join();
  }

  gripper_cmd_pub.reset();
  end_of_actions_pub.reset();
  actions_sub_.reset();
  wall_timer_.reset();

  ctl.solver().removeTask(ctl.compEETask);
  
  ctl.solver().removeTask(ctl.compEETask);
}

void SVLRAction::actionsCallback(const std::shared_ptr<const svlr_msgs::msg::Actions> msg)
{

  std::unique_lock<std::mutex> lock(actions_mutex_);
  // if (!running_actions_.load()) 
  // {

    if (!msg || msg->actions.empty()) 
    {
      mc_rtc::log::warning("SVLRAction::actionsCallback: received empty actions message — ignoring");
      return;
    }

    // Take only the last action and reset the rest
    // auto last_action = msg->actions.back();

    auto first_action = msg->actions.front();
    actions_.actions.clear();
    // actions_.actions.push_back(last_action);
    actions_.actions.push_back(first_action); // keep first action for gripper command if multiple actions received

    target_pose_ = geometryToPTransform(first_action.pose);

    running_actions_.store(true);

    last_action_time_ = std::chrono::steady_clock::now();
    actions_done_.store(false);


    if(!wall_timer_started_)
    {
      wall_timer_started_ = true;
      mc_rtc::log::info("SVLRAction Wall timer started");
      wall_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(5000),
    [this]() {
      auto now = std::chrono::steady_clock::now();
      if (std::chrono::duration_cast<std::chrono::seconds>(now - last_action_time_).count() > 5) {
        actions_done_.store(true);
      }
    });
    }
  // }
}

sva::PTransformd SVLRAction::geometryToPTransform(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  Eigen::Vector3d p(pose.position.x, pose.position.y, pose.position.z);
  return sva::PTransformd(q, p);
}

geometry_msgs::msg::Pose SVLRAction::pTransformToGeometry(const sva::PTransformd & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();
  Eigen::Quaterniond q(pose.rotation());
  msg.orientation.w = q.w();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  return msg;
}

void SVLRAction::gripperThreadFunction()
{
  std_msgs::msg::Int16 gripper_cmd;
  {
    std::lock_guard<std::mutex> lock(actions_mutex_);
    if (!actions_.actions.empty()) 
    {
      gripper_cmd = actions_.actions.back().gripper_cmd;
    } 
    else 
    {
      mc_rtc::log::warning("SVLRAction: gripper thread found empty actions_.actions");
      // decide default gripper_cmd or return early
    }
  }
  if(last_gripper_cmd_.data != gripper_cmd.data)
  {
    gripper_idle_.store(false);
    gripper_cmd_pub->publish(gripper_cmd);
    // wait the intended duration (simulate gripper motion time)
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    gripper_idle_.store(true);
    last_gripper_cmd_ = gripper_cmd;
  }
  robot_finished_moving_.store(true);
}

EXPORT_SINGLE_STATE("SVLRAction", SVLRAction)