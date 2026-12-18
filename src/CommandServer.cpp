#include "CommandServer.h"

#include <chrono>
#include <string>

using namespace std::chrono_literals;

CommandServer::CommandServer()
{
  node_ = std::make_shared<rclcpp::Node>("mc_svlr_command_server");

  server_ = rclcpp_action::create_server<ExecuteCommand>(
      node_, "/svlr/execute_command", [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteCommand::Goal>)
      { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; }, [this](const std::shared_ptr<GoalHandle> & handle)
      { return cancelGoal(handle); }, [this](const std::shared_ptr<GoalHandle> & handle) { acceptGoal(handle); });

  get_state_service_ = node_->create_service<svlr_msgs::srv::GetState>(
      "/svlr/get_state",
      [this](const std::shared_ptr<svlr_msgs::srv::GetState::Request> &,
             const std::shared_ptr<svlr_msgs::srv::GetState::Response> & response) { answerGetState(response); });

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

void CommandServer::reportState(const Eigen::Vector3d & position, RobotState state)
{
  std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
  if(lock)
  {
    position_ = position;
    state_ = state;
  }
}

void CommandServer::answerGetState(const std::shared_ptr<svlr_msgs::srv::GetState::Response> & response)
{
  using Response = svlr_msgs::srv::GetState::Response;

  std::lock_guard<std::mutex> lock(state_mutex_);
  response->position.x = position_.x();
  response->position.y = position_.y();
  response->position.z = position_.z();
  switch(state_)
  {
    case RobotState::WaitingForStart:
      response->state = Response::WAITING_FOR_START;
      break;
    case RobotState::Ready:
      response->state = Response::READY;
      break;
    case RobotState::Moving:
      response->state = Response::MOVING;
      break;
    case RobotState::Homing:
      response->state = Response::HOMING;
      break;
  }
}

void CommandServer::acceptGoal(const std::shared_ptr<GoalHandle> & handle)
{
  const auto & goal = *handle->get_goal();
  const Eigen::Vector3d position(goal.position.x, goal.position.y, goal.position.z);
  bool known_type = true;
  auto type = Command::Type::MoveTo;
  switch(goal.type)
  {
    case ExecuteCommand::Goal::MOVE_TO:
      break;
    case ExecuteCommand::Goal::END_BATCH:
      type = Command::Type::EndBatch;
      break;
    case ExecuteCommand::Goal::SET_GRIPPER:
      type = Command::Type::SetGripper;
      break;
    default:
      known_type = false;
  }
  auto command = std::make_shared<Command>(type, position, goal.opening);
  active_goals_.push_back({handle, command});
  if(!known_type)
  {
    // Never reaches the control loop: publishUpdates() reports it
    command->finish(ExecuteCommand::Result::REJECTED, "unknown command type " + std::to_string(goal.type));
    return;
  }

  std::lock_guard<std::mutex> lock(received_mutex_);
  received_.push_back(command);
}

rclcpp_action::CancelResponse CommandServer::cancelGoal(const std::shared_ptr<GoalHandle> & handle)
{
  for(const auto & goal : active_goals_)
  {
    // Only a motion can be stopped: neither homing nor a gripper command that was sent
    if(goal.handle == handle && goal.command->type() == Command::Type::MoveTo)
    {
      goal.command->requestCancel();
      return rclcpp_action::CancelResponse::ACCEPT;
    }
  }
  return rclcpp_action::CancelResponse::REJECT;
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
      if(result->outcome == ExecuteCommand::Result::REACHED || result->outcome == ExecuteCommand::Result::SENT)
      {
        it->handle->succeed(result);
      }
      else if(result->outcome == ExecuteCommand::Result::CANCELLED && it->handle->is_canceling())
      {
        it->handle->canceled(result);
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
