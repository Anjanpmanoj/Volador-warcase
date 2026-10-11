#ifndef MISSION_MANAGER_NODE_HPP_
#define MISSION_MANAGER_NODE_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"

#include "messages/msg/tracked_target_array.hpp"
#include "messages/msg/target_history.hpp"
#include "messages/msg/mission_state.hpp"
#include "messages/msg/selected_target.hpp"
#include "messages/msg/system_event.hpp"
#include "messages/srv/select_target.hpp"
#include "messages/srv/resume_patrol.hpp"

#include "mission_manager/state_machine.hpp"
#include "mission_manager/transition_manager.hpp"
#include "mission_manager/target_selector.hpp"
#include "mission_manager/log_manager.hpp"
#include "mission_manager/health_manager.hpp"
#include "mission_manager/action_manager.hpp"

class MissionManagerNode : public rclcpp::Node
{
public:
  MissionManagerNode();
  ~MissionManagerNode() override = default;

private:
  // Subscriptions
  void trackedTargetsCallback(const messages::msg::TrackedTargetArray::SharedPtr msg);
  void targetHistoryCallback(const messages::msg::TargetHistory::SharedPtr msg);

  // Operator topic subscription (HITL - source-agnostic).
  // Accepts SelectedTarget from CLI, debug panel, GCS, or any future UI
  // publishing to /operator/selected_target. Mission Manager never knows the source.
  void operatorSelectionCallback(const messages::msg::SelectedTarget::SharedPtr msg);

  // Services
  void selectTargetCallback(
    const std::shared_ptr<messages::srv::SelectTarget::Request> request,
    std::shared_ptr<messages::srv::SelectTarget::Response> response);
  void resumePatrolCallback(
    const std::shared_ptr<messages::srv::ResumePatrol::Request> request,
    std::shared_ptr<messages::srv::ResumePatrol::Response> response);

  // Timers and Loop
  void evaluateMission();
  void publishHeartbeatAndHealth();

  // Helper Methods
  void transitionTo(uint32_t next_state, uint32_t event_type, uint32_t target_id, const std::string & description);
  void selectActiveTarget(const messages::msg::TrackedTarget & target, const std::string & selected_by);
  void clearActiveTarget(const std::string & selected_by);
  void publishSystemEvent(uint32_t event_type, uint32_t target_id, const std::string & description);
  bool isHistoryFreshLocked(const messages::msg::TargetHistory & history, const rclcpp::Time & now_time) const;
  std::optional<messages::msg::TargetHistory> getHistoryLocked(uint32_t target_id) const;

  // Subscribers & Publishers
  rclcpp::Subscription<messages::msg::TrackedTargetArray>::SharedPtr tracked_targets_sub_;
  rclcpp::Subscription<messages::msg::TargetHistory>::SharedPtr target_history_sub_;

  rclcpp::Publisher<messages::msg::MissionState>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<messages::msg::SelectedTarget>::SharedPtr selected_target_pub_;
  rclcpp::Publisher<messages::msg::SystemEvent>::SharedPtr system_event_pub_;

  // Services
  rclcpp::Service<messages::srv::SelectTarget>::SharedPtr select_target_server_;
  rclcpp::Service<messages::srv::ResumePatrol>::SharedPtr resume_patrol_server_;

  // Timers
  rclcpp::TimerBase::SharedPtr evaluation_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  // Data & State
  mutable std::mutex data_mutex_;
  std::vector<messages::msg::TrackedTarget> latest_tracked_targets_;
  std::map<uint32_t, messages::msg::TargetHistory> target_histories_;

  StateMachine state_machine_;
  TransitionManager transition_manager_;
  TargetSelector target_selector_;
  std::unique_ptr<LogManager> log_manager_;
  std::unique_ptr<HealthManager> health_manager_;
  std::unique_ptr<ActionManager> action_manager_;

  // Parameters
  double publish_rate_{5.0};
  double search_timeout_{20.0};
  double minimum_confidence_{0.35};
  double max_target_age_{3.0};
  bool enable_auto_selection_{false};  // HITL mode: operator must select target explicitly
  double search_radius_{20.0};
  double desired_follow_distance_{10.0};
  double track_lost_timeout_{5.0};
  bool validation_follow_mode_{false};

  // Node Variables
  uint32_t active_target_id_{0U};
  uint32_t operator_selected_target_id_{0U};
  bool operator_lock_active_{false};
  bool is_startup_{true};
  bool operator_cleared_{false};
  rclcpp::Time lost_target_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_search_request_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time active_target_last_seen_{0, 0, RCL_ROS_TIME};

  // Physical target lock variables
  bool locked_target_active_{false};
  uint32_t locked_target_id_{0U};
  geometry_msgs::msg::Point locked_target_last_position_;
  std::string locked_target_class_;
  rclcpp::Time locked_target_last_seen_{0, 0, RCL_ROS_TIME};
  bool locked_target_was_lost_{false};

  // Pre-allocated messages to avoid dynamic allocation in loops
  messages::msg::MissionState state_msg_;
  messages::msg::SelectedTarget selected_target_msg_;
  messages::msg::SystemEvent system_event_msg_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter>& parameters);
};

#endif  // MISSION_MANAGER_NODE_HPP_
