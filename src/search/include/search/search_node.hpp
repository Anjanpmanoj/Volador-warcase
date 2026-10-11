#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "messages/action/search_target.hpp"
#include "messages/msg/mission_state.hpp"
#include "messages/msg/search_command.hpp"
#include "messages/msg/target_history.hpp"
#include "messages/srv/cancel_search.hpp"

#include "search/event_manager.hpp"
#include "search/log_manager.hpp"
#include "search/prediction_manager.hpp"
#include "search/reacquisition_manager.hpp"
#include "search/search_pattern_manager.hpp"
#include "search/timeout_manager.hpp"

class SearchNode : public rclcpp::Node
{
public:
  SearchNode();
  ~SearchNode();

private:
  using SearchTarget = messages::action::SearchTarget;
  using GoalHandleSearchTarget = rclcpp_action::ServerGoalHandle<SearchTarget>;

  PredictionManager prediction_manager_;
  SearchPatternManager search_pattern_manager_;
  ReacquisitionManager reacquisition_manager_;
  TimeoutManager timeout_manager_;
  std::unique_ptr<EventManager> event_manager_;
  std::unique_ptr<LogManager> log_manager_;

  rclcpp::Subscription<messages::msg::TargetHistory>::SharedPtr target_history_sub_;
  rclcpp::Subscription<messages::msg::MissionState>::SharedPtr mission_state_sub_;
  rclcpp::Publisher<messages::msg::SearchCommand>::SharedPtr search_command_pub_;
  rclcpp_action::Server<SearchTarget>::SharedPtr search_target_server_;
  rclcpp::Service<messages::srv::CancelSearch>::SharedPtr cancel_search_server_;

  double search_timeout_{};
  double search_radius_{};
  double prediction_horizon_{};
  std::string pattern_type_;

  std::thread search_thread_;
  std::atomic<bool> search_active_{false};
  std::shared_ptr<std::atomic<bool>> current_active_flag_;
  std::atomic<bool> search_paused_{false};

  std::mutex history_mutex_;
  std::map<uint32_t, messages::msg::TargetHistory> target_histories_;

  void targetHistoryCallback(const messages::msg::TargetHistory::SharedPtr msg);
  void missionStateCallback(const messages::msg::MissionState::SharedPtr msg);
  void cancelSearchCallback(
    const std::shared_ptr<messages::srv::CancelSearch::Request> request,
    std::shared_ptr<messages::srv::CancelSearch::Response> response);
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const SearchTarget::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleSearchTarget> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandleSearchTarget> goal_handle);
  void execute(const std::shared_ptr<GoalHandleSearchTarget> goal_handle);
  void searchThreadFunc(const std::shared_ptr<GoalHandleSearchTarget> goal_handle, std::shared_ptr<std::atomic<bool>> active_flag);
};
