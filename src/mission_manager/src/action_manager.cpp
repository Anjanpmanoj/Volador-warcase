#include "mission_manager/action_manager.hpp"

ActionManager::ActionManager(
  rclcpp::Node::SharedPtr node)
: node_(node)
{
  follow_client_ =
    rclcpp_action::create_client<FollowTarget>(
    node_,
    "follow_target");

  search_client_ =
    rclcpp_action::create_client<SearchTarget>(
    node_,
    "search_target");
}

void ActionManager::sendFollowGoal(
  uint32_t target_id,
  float desired_distance)
{
  if (follow_goal_handle_) {
    RCLCPP_INFO(node_->get_logger(), "Canceling previous follow goal before sending new one for target ID: %u", target_id);
    follow_client_->async_cancel_goal(follow_goal_handle_);
    follow_goal_handle_ = nullptr;
  }

  FollowTarget::Goal goal;
  goal.target_id = target_id;
  goal.desired_distance = desired_distance;

  RCLCPP_INFO(node_->get_logger(), "Sending follow goal for target ID: %u", target_id);

  auto send_goal_options = rclcpp_action::Client<FollowTarget>::SendGoalOptions();

  send_goal_options.goal_response_callback =
    [this](FollowGoalHandle::SharedPtr goal_handle) {
      if (!goal_handle) {
        RCLCPP_ERROR(node_->get_logger(), "Follow goal was rejected by server");
      } else {
        RCLCPP_INFO(node_->get_logger(), "Follow goal accepted by server");
        this->follow_goal_handle_ = goal_handle;
      }
    };

  send_goal_options.feedback_callback =
    std::bind(
    &ActionManager::followFeedbackCallback, this, std::placeholders::_1,
    std::placeholders::_2);

  send_goal_options.result_callback =
    std::bind(&ActionManager::followResultCallback, this, std::placeholders::_1);

  follow_client_->async_send_goal(goal, send_goal_options);
}

void ActionManager::sendSearchGoal(
  uint32_t target_id,
  double x,
  double y,
  double z,
  float radius)
{
  SearchTarget::Goal goal;
  goal.target_id = target_id;
  goal.last_known_position.x = x;
  goal.last_known_position.y = y;
  goal.last_known_position.z = z;
  goal.radius = radius;

  RCLCPP_INFO(node_->get_logger(), "Sending search goal for target ID: %u", target_id);

  auto send_goal_options = rclcpp_action::Client<SearchTarget>::SendGoalOptions();

  send_goal_options.goal_response_callback =
    [this](SearchGoalHandle::SharedPtr goal_handle) {
      if (!goal_handle) {
        RCLCPP_ERROR(node_->get_logger(), "Search goal was rejected by server");
      } else {
        RCLCPP_INFO(node_->get_logger(), "Search goal accepted by server");
        this->search_goal_handle_ = goal_handle;
      }
    };

  send_goal_options.feedback_callback =
    std::bind(
    &ActionManager::searchFeedbackCallback, this, std::placeholders::_1,
    std::placeholders::_2);

  send_goal_options.result_callback =
    std::bind(&ActionManager::searchResultCallback, this, std::placeholders::_1);

  search_client_->async_send_goal(goal, send_goal_options);
}

void ActionManager::followFeedbackCallback(
  FollowGoalHandle::SharedPtr,
  const std::shared_ptr<const FollowTarget::Feedback> feedback)
{
  RCLCPP_DEBUG(
    node_->get_logger(), "Follow feedback received. Current distance: %.2f",
    feedback->current_distance);
}

void ActionManager::searchFeedbackCallback(
  SearchGoalHandle::SharedPtr,
  const std::shared_ptr<const SearchTarget::Feedback> feedback)
{
  RCLCPP_DEBUG(
    node_->get_logger(), "Search feedback received. Elapsed time: %.2f", feedback->elapsed_time);
}

void ActionManager::followResultCallback(
  const FollowGoalHandle::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(node_->get_logger(), "Follow goal completed");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(
        node_->get_logger(), "Follow goal was aborted: %s",
        result.result->reason.c_str());
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(node_->get_logger(), "Follow goal was canceled");
      break;
    default:
      RCLCPP_ERROR(node_->get_logger(), "Unknown follow goal result code");
      break;
  }
  follow_goal_handle_ = nullptr;
}

void ActionManager::searchResultCallback(
  const SearchGoalHandle::WrappedResult & result)
{
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(
        node_->get_logger(), "Search goal completed. Target reacquired: %s",
        result.result->target_reacquired ? "YES" : "NO");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(node_->get_logger(), "Search goal was aborted");
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_INFO(node_->get_logger(), "Search goal was canceled");
      break;
    default:
      RCLCPP_ERROR(node_->get_logger(), "Unknown search goal result code");
      break;
  }
  search_goal_handle_ = nullptr;
}

void ActionManager::cancelFollowGoal()
{
  if (follow_goal_handle_) {
    RCLCPP_INFO(node_->get_logger(), "Canceling active follow goal");
    follow_client_->async_cancel_goal(follow_goal_handle_);
    follow_goal_handle_ = nullptr;
  }
}

void ActionManager::cancelSearchGoal()
{
  if (search_goal_handle_) {
    RCLCPP_INFO(node_->get_logger(), "Canceling active search goal");
    search_client_->async_cancel_goal(search_goal_handle_);
    search_goal_handle_ = nullptr;
  }
}

bool ActionManager::isSearchGoalActive() const
{
  return search_goal_handle_ != nullptr;
}
