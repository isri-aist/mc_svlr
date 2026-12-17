#include "CommandServer.h"

#include <chrono>

using namespace std::chrono_literals;

CommandServer::CommandServer()
{
  node_ = std::make_shared<rclcpp::Node>("mc_svlr_command_server");

  server_ = rclcpp_action::create_server<ExecuteCommand>(
      node_, "/svlr/execute_command", [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteCommand::Goal>)
      { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
      [](const std::shared_ptr<GoalHandle> &) { return rclcpp_action::CancelResponse::REJECT; },
      [this](const std::shared_ptr<GoalHandle> & handle) { acceptGoal(handle); });

  update_timer_ = node_->create_wall_timer(50ms, [this]() { publishUpdates(); });

  ros_thread_ = std::thread(
      [this]()
      {
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node_);
        while(running_ && rclcpp::ok())
        {
          executor.spin_once(100ms);
        }
      });
}

CommandServer::~CommandServer()
{
  running_ = false;
  ros_thread_.join();
}

std::shared_ptr<Command> CommandServer::receive()
{
  std::unique_lock<std::mutex> lock(received_mutex_, std::try_to_lock);
  if(!lock || received_.empty())
  {
    return nullptr;
  }
  auto command = received_.front();
  received_.pop_front();
  return command;
}

void CommandServer::acceptGoal(const std::shared_ptr<GoalHandle> & handle)
{
  const auto & position = handle->get_goal()->position;
  auto command = std::make_shared<Command>(Eigen::Vector3d(position.x, position.y, position.z));
  active_goals_.push_back({handle, command});

  std::lock_guard<std::mutex> lock(received_mutex_);
  received_.push_back(command);
}

void CommandServer::publishUpdates()
{
  for(auto it = active_goals_.begin(); it != active_goals_.end();)
  {
    const auto & command = *it->command;
    if(command.finished())
    {
      auto result = std::make_shared<ExecuteCommand::Result>();
      result->outcome = command.outcome();
      result->reason = command.reason();
      if(result->outcome == ExecuteCommand::Result::REACHED)
      {
        it->handle->succeed(result);
      }
      else
      {
        it->handle->abort(result);
      }
      it = active_goals_.erase(it);
      continue;
    }

    if(command.remainingDistance() >= 0)
    {
      auto feedback = std::make_shared<ExecuteCommand::Feedback>();
      feedback->remaining_distance = command.remainingDistance();
      it->handle->publish_feedback(feedback);
    }
    ++it;
  }
}
