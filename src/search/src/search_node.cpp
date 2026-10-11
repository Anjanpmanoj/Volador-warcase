#include "search/search_node.hpp"

#include <functional>

SearchNode::SearchNode()
: Node("search_node")
{
  declare_parameter("search_timeout", 10.0);
  declare_parameter("search_radius", 25.0);
  declare_parameter("prediction_horizon", 2.0);
  declare_parameter("pattern_type", "spiral");

  search_timeout_ = get_parameter("search_timeout").as_double();
  search_radius_ = get_parameter("search_radius").as_double();
  prediction_horizon_ = get_parameter("prediction_horizon").as_double();
  pattern_type_ = get_parameter("pattern_type").as_string();

  event_manager_ = std::make_unique<EventManager>(this);
  log_manager_ = std::make_unique<LogManager>(this);

  search_command_pub_ = create_publisher<messages::msg::SearchCommand>("/control/search_command", 10);
  target_history_sub_ = create_subscription<messages::msg::TargetHistory>(
    "/targets/history", 10, std::bind(&SearchNode::targetHistoryCallback, this, std::placeholders::_1));
  mission_state_sub_ = create_subscription<messages::msg::MissionState>(
    "/mission/state", 10, std::bind(&SearchNode::missionStateCallback, this, std::placeholders::_1));

  search_target_server_ = rclcpp_action::create_server<SearchTarget>(
    this,
    "search_target",
    std::bind(&SearchNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&SearchNode::handleCancel, this, std::placeholders::_1),
    std::bind(&SearchNode::handleAccepted, this, std::placeholders::_1));

  cancel_search_server_ = create_service<messages::srv::CancelSearch>(
    "cancel_search",
    std::bind(&SearchNode::cancelSearchCallback, this, std::placeholders::_1, std::placeholders::_2));
}

SearchNode::~SearchNode()
{
  search_active_ = false;
  if (current_active_flag_) {
    *current_active_flag_ = false;
  }
  if (search_thread_.joinable()) {
    search_thread_.join();
  }
}

void SearchNode::targetHistoryCallback(const messages::msg::TargetHistory::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(history_mutex_);
  target_histories_[msg->target_id] = *msg;
}

void SearchNode::missionStateCallback(const messages::msg::MissionState::SharedPtr msg)
{
  const uint32_t state = msg->current_state;
  search_paused_ = !(state == 5U);
}

void SearchNode::cancelSearchCallback(
  const std::shared_ptr<messages::srv::CancelSearch::Request> request,
  std::shared_ptr<messages::srv::CancelSearch::Response> response)
{
  (void)request;
  if (!search_active_) {
    response->success = false;
    response->message = "No active search to cancel";
    return;
  }

  search_active_ = false;
  if (current_active_flag_) {
    *current_active_flag_ = false;
  }
  event_manager_->publishEvent(6U, 0U, "Search cancelled by operator");
  response->success = true;
  response->message = "Search cancelled";
}

rclcpp_action::GoalResponse SearchNode::handleGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const SearchTarget::Goal> goal)
{
  (void)uuid;
  (void)goal;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SearchNode::handleCancel(const std::shared_ptr<GoalHandleSearchTarget> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SearchNode::handleAccepted(const std::shared_ptr<GoalHandleSearchTarget> goal_handle)
{
  execute(goal_handle);
}

void SearchNode::execute(const std::shared_ptr<GoalHandleSearchTarget> goal_handle)
{
  if (current_active_flag_) {
    *current_active_flag_ = false;
  }
  if (search_thread_.joinable()) {
    search_thread_.detach();
  }

  search_active_ = true;
  current_active_flag_ = std::make_shared<std::atomic<bool>>(true);
  search_thread_ = std::thread(&SearchNode::searchThreadFunc, this, goal_handle, current_active_flag_);
}

void SearchNode::searchThreadFunc(
  const std::shared_ptr<GoalHandleSearchTarget> goal_handle,
  std::shared_ptr<std::atomic<bool>> active_flag)
{
  const auto goal = goal_handle->get_goal();
  const uint32_t target_id = goal->target_id;
  const geometry_msgs::msg::Point last_known_pos = goal->last_known_position;
  const float active_radius = goal->radius > 0.0F ? goal->radius : static_cast<float>(search_radius_);

  timeout_manager_.startSearch();
  const auto start_time = now();
  rclcpp::Rate rate(10.0);

  while (rclcpp::ok() && *active_flag) {
    if (goal_handle->is_canceling()) {
      auto result = std::make_shared<SearchTarget::Result>();
      result->success = false;
      result->target_reacquired = false;
      goal_handle->canceled(result);
      *active_flag = false;
      search_active_ = false;
      return;
    }

    if (search_paused_) {
      rate.sleep();
      continue;
    }

    messages::msg::TargetHistory history;
    bool has_history = false;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      const auto it = target_histories_.find(target_id);
      if (it != target_histories_.end()) {
        history = it->second;
        has_history = true;
      }
    }

    PredictedPosition predicted{last_known_pos.x, last_known_pos.y, last_known_pos.z};
    if (has_history) {
      predicted = prediction_manager_.predict(history, prediction_horizon_);
    }

    const double elapsed = (now() - start_time).seconds();
    auto command = search_pattern_manager_.generateSearchCommand(
      target_id, predicted, active_radius, search_timeout_, elapsed, pattern_type_);
    command.header.stamp = now();
    command.header.frame_id = "world";
    command.interface_version = 1;
    search_command_pub_->publish(command);

    if (has_history && reacquisition_manager_.detectReacquisition(history, target_id)) {
      event_manager_->publishEvent(5U, target_id, "Target reacquired during search");
      auto result = std::make_shared<SearchTarget::Result>();
      result->success = true;
      result->target_reacquired = true;
      goal_handle->succeed(result);
      *active_flag = false;
      search_active_ = false;
      return;
    }

    if (timeout_manager_.searchExpired(search_timeout_)) {
      event_manager_->publishEvent(6U, target_id, "Search timeout reached");
      auto result = std::make_shared<SearchTarget::Result>();
      result->success = false;
      result->target_reacquired = false;
      goal_handle->succeed(result);
      *active_flag = false;
      search_active_ = false;
      return;
    }

    auto feedback = std::make_shared<SearchTarget::Feedback>();
    feedback->elapsed_time = static_cast<float>(elapsed);
    feedback->area_covered = 3.14159F * active_radius * active_radius * static_cast<float>(elapsed / search_timeout_);
    feedback->target_found = false;
    goal_handle->publish_feedback(feedback);
    rate.sleep();
  }
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SearchNode>());
  rclcpp::shutdown();
  return 0;
}
