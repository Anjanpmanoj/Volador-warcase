#include "mission_manager/mission_manager_node.hpp"
#include "mission_manager/confidence_scoring_strategy.hpp"
#include "mission_manager/event_ids.hpp"

#include <stdexcept>
#include <algorithm>

namespace
{
constexpr uint32_t kInterfaceVersion = 1U;
}

MissionManagerNode::MissionManagerNode()
: Node("mission_manager"),
  target_selector_(std::make_shared<ConfidenceScoringStrategy>())
{
  // Declare and retrieve parameters
  declare_parameter("publish_rate", 5.0);
  declare_parameter("search_timeout", 20.0);
  declare_parameter("minimum_confidence", 0.35);
  declare_parameter("max_target_age", 3.0);
  declare_parameter("enable_auto_selection", true);
  declare_parameter("search_radius", 20.0);
  declare_parameter("desired_follow_distance", 15.0);
  declare_parameter("track_lost_timeout", 5.0);
  declare_parameter("validation_follow_mode", false);

  publish_rate_ = get_parameter("publish_rate").as_double();
  search_timeout_ = get_parameter("search_timeout").as_double();
  minimum_confidence_ = get_parameter("minimum_confidence").as_double();
  max_target_age_ = get_parameter("max_target_age").as_double();
  enable_auto_selection_ = get_parameter("enable_auto_selection").as_bool();
  search_radius_ = get_parameter("search_radius").as_double();
  desired_follow_distance_ = get_parameter("desired_follow_distance").as_double();
  track_lost_timeout_ = get_parameter("track_lost_timeout").as_double();
  validation_follow_mode_ = get_parameter("validation_follow_mode").as_bool();

  parameter_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&MissionManagerNode::onSetParameters, this, std::placeholders::_1));

  // Validate parameters
  if (publish_rate_ <= 0.0) {
    RCLCPP_ERROR(get_logger(), "Parameter publish_rate must be greater than 0");
    throw std::invalid_argument("publish_rate must be greater than 0");
  }
  if (search_timeout_ < 0.0) {
    RCLCPP_ERROR(get_logger(), "Parameter search_timeout must be non-negative");
    throw std::invalid_argument("search_timeout must be non-negative");
  }
  if (minimum_confidence_ < 0.0 || minimum_confidence_ > 1.0) {
    RCLCPP_ERROR(get_logger(), "Parameter minimum_confidence must be between 0.0 and 1.0 (inclusive)");
    throw std::invalid_argument("minimum_confidence must be between 0.0 and 1.0");
  }
  if (max_target_age_ < 0.0) {
    RCLCPP_ERROR(get_logger(), "Parameter max_target_age must be non-negative");
    throw std::invalid_argument("max_target_age must be non-negative");
  }
  if (track_lost_timeout_ < 0.0) {
    RCLCPP_ERROR(get_logger(), "Parameter track_lost_timeout must be non-negative");
    throw std::invalid_argument("track_lost_timeout must be non-negative");
  }

  // Initialize managers
  log_manager_ = std::make_unique<LogManager>(this);

  // Publishers
  mission_state_pub_ = create_publisher<messages::msg::MissionState>("/mission/state", 10);
  selected_target_pub_ = create_publisher<messages::msg::SelectedTarget>("/mission/selected_target", 10);
  system_event_pub_ = create_publisher<messages::msg::SystemEvent>("/system/events", 10);

  // Subscriptions
  tracked_targets_sub_ = create_subscription<messages::msg::TrackedTargetArray>(
    "/targets/tracked", 10, std::bind(&MissionManagerNode::trackedTargetsCallback, this, std::placeholders::_1));
  target_history_sub_ = create_subscription<messages::msg::TargetHistory>(
    "/targets/history", 10, std::bind(&MissionManagerNode::targetHistoryCallback, this, std::placeholders::_1));

  // Services
  select_target_server_ = create_service<messages::srv::SelectTarget>(
    "/mission/select_target",
    std::bind(&MissionManagerNode::selectTargetCallback, this, std::placeholders::_1, std::placeholders::_2));
  resume_patrol_server_ = create_service<messages::srv::ResumePatrol>(
    "resume_patrol",
    std::bind(&MissionManagerNode::resumePatrolCallback, this, std::placeholders::_1, std::placeholders::_2));

  // Start state machine in IDLE
  state_machine_.transitionTo(StateMachine::IDLE, now());

  // Timers
  const auto eval_period = std::chrono::duration<double>(1.0 / publish_rate_);
  evaluation_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(eval_period),
    std::bind(&MissionManagerNode::evaluateMission, this));

  heartbeat_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(eval_period),
    std::bind(&MissionManagerNode::publishHeartbeatAndHealth, this));

  log_manager_->logInfo("Mission Manager successfully initialized in IDLE state");
}

void MissionManagerNode::trackedTargetsCallback(const messages::msg::TrackedTargetArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_tracked_targets_.assign(msg->targets.begin(), msg->targets.end());
}

void MissionManagerNode::targetHistoryCallback(const messages::msg::TargetHistory::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  target_histories_[msg->target_id] = *msg;
}

void MissionManagerNode::selectTargetCallback(
  const std::shared_ptr<messages::srv::SelectTarget::Request> request,
  std::shared_ptr<messages::srv::SelectTarget::Response> response)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  
  if (request->target_id == 0U) {
    std::cout << "[UNLOCK] target_id=0\n";
    operator_lock_active_ = false;
    operator_selected_target_id_ = 0U;
    operator_cleared_ = false;
    locked_target_active_ = false;
    locked_target_id_ = 0U;
    locked_target_was_lost_ = false;

    clearActiveTarget("operator");
    if (action_manager_) {
      action_manager_->cancelFollowGoal();
    }
    transitionTo(StateMachine::SEARCH, EventID::TARGET_LOST, 0U, "Operator manually unlocked target");
    std::cout << "[SEARCH] multi-target selection enabled\n";
    response->success = true;
    response->message = "Target lock released, returning to SEARCH";
    return;
  }

  std::cout << "[LOCK] target_id=" << request->target_id << "\n";
  operator_selected_target_id_ = request->target_id;
  operator_lock_active_ = true;
  operator_cleared_ = false;

  locked_target_active_ = true;
  locked_target_id_ = request->target_id;
  locked_target_was_lost_ = false;

  // Find target in latest tracked targets or history
  auto it = std::find_if(latest_tracked_targets_.begin(), latest_tracked_targets_.end(),
    [request](const messages::msg::TrackedTarget & t) {
      return t.target_id == request->target_id;
    });

  if (it != latest_tracked_targets_.end()) {
    locked_target_last_position_ = it->position;
    locked_target_class_ = it->class_name;
    selectActiveTarget(*it, "operator");
  } else {
    // Look up in history
    auto hist_it = target_histories_.find(request->target_id);
    if (hist_it != target_histories_.end() && !hist_it->second.history.empty()) {
      const auto& last_sample = hist_it->second.history.back();
      locked_target_last_position_ = last_sample.position;
      locked_target_class_ = last_sample.class_name;
      selectActiveTarget(last_sample, "operator");
    } else {
      messages::msg::TrackedTarget dummy;
      dummy.target_id = request->target_id;
      dummy.class_name = "tank";
      selectActiveTarget(dummy, "operator");
    }
  }

  locked_target_last_seen_ = now();
  active_target_last_seen_ = now();

  transitionTo(StateMachine::TRACK, EventID::TARGET_SELECTED, request->target_id, "Operator selected target");
  std::cout << "[LOCKED] active target=" << request->target_id << "\n";

  response->success = true;
  response->message = "Target successfully selected";
}

void MissionManagerNode::resumePatrolCallback(
  const std::shared_ptr<messages::srv::ResumePatrol::Request> request,
  std::shared_ptr<messages::srv::ResumePatrol::Response> response)
{
  (void)request;
  std::lock_guard<std::mutex> lock(data_mutex_);

  operator_lock_active_ = false;
  operator_selected_target_id_ = 0U;
  operator_cleared_ = true;

  locked_target_active_ = false;
  locked_target_id_ = 0U;
  locked_target_was_lost_ = false;

  clearActiveTarget("operator");

  if (action_manager_) {
    action_manager_->cancelFollowGoal();
  }

  transitionTo(StateMachine::IDLE, EventID::PATROL_RESUMED, 0U, "Operator cleared mission / resumed patrol");

  response->success = true;
  response->message = "Mission successfully cleared and returned to IDLE";
}

void MissionManagerNode::transitionTo(uint32_t next_state, uint32_t event_type, uint32_t target_id, const std::string & description)
{
  uint32_t current_state = state_machine_.getCurrentState().current_state;
  if (!transition_manager_.canTransition(current_state, next_state)) {
    log_manager_->logWarning("Rejected invalid mission transition from " + 
      std::to_string(current_state) + " to " + std::to_string(next_state));
    return;
  }

  std::string current_name = (current_state == StateMachine::IDLE) ? "IDLE" :
                             (current_state == StateMachine::TRACK) ? "FOLLOWING" :
                             (current_state == StateMachine::SEARCH) ? "TARGET_LOST" : "UNKNOWN";
  std::string next_name = (next_state == StateMachine::IDLE) ? "IDLE" :
                          (next_state == StateMachine::TRACK) ? "FOLLOWING" :
                          (next_state == StateMachine::SEARCH) ? "TARGET_LOST" : "UNKNOWN";

  if (state_machine_.transitionTo(next_state, now())) {
    if (action_manager_) {
      if (current_state == StateMachine::TRACK && next_state != StateMachine::TRACK) {
        action_manager_->cancelFollowGoal();
      } else if (current_state == StateMachine::SEARCH && next_state != StateMachine::SEARCH) {
        action_manager_->cancelSearchGoal();
      }
    }

    publishSystemEvent(event_type, target_id, description);
    mission_state_pub_->publish(state_machine_.getCurrentState());
    
    std::string transition_log = description + " (Mission State: " + current_name + " -> " + next_name + ")";
    log_manager_->logInfo(transition_log);
    std::cout << "[MISSION] " << transition_log << std::endl;

    if (action_manager_) {
      if (next_state == StateMachine::TRACK) {
        action_manager_->sendFollowGoal(target_id, static_cast<float>(desired_follow_distance_));
      } else if (next_state == StateMachine::SEARCH) {
        double x = 0.0, y = 0.0, z = 10.0;
        if (target_id != 0) {
          auto it = target_histories_.find(target_id);
          if (it != target_histories_.end() && !it->second.history.empty()) {
            x = it->second.history.back().position.x;
            y = it->second.history.back().position.y;
            z = it->second.history.back().position.z;
          }
        }
        action_manager_->sendSearchGoal(target_id, x, y, z, static_cast<float>(search_radius_));
      }
    }
  } else {
    // Intra-state switch: if we are in TRACK (FOLLOWING) and target_id is different, re-issue follow goal
    if (next_state == StateMachine::TRACK && action_manager_) {
      std::string swap_log = "Mission State remains FOLLOWING, but target ID changed to " + std::to_string(target_id) + ". Re-sending follow goal.";
      log_manager_->logInfo(swap_log);
      std::cout << "[MISSION] " << swap_log << std::endl;
      action_manager_->cancelFollowGoal();
      action_manager_->sendFollowGoal(target_id, static_cast<float>(desired_follow_distance_));
    }
  }
}

void MissionManagerNode::selectActiveTarget(const messages::msg::TrackedTarget & target, const std::string & selected_by)
{
  active_target_id_ = target.target_id;

  selected_target_msg_.header.stamp = now();
  selected_target_msg_.header.frame_id = target.frame_id;
  selected_target_msg_.interface_version = kInterfaceVersion;
  selected_target_msg_.target_id = target.target_id;
  selected_target_msg_.class_id = target.class_id;
  selected_target_msg_.confidence = target.confidence;
  selected_target_msg_.valid = true;
  selected_target_msg_.selected_by = selected_by;
  selected_target_msg_.operator_selected_target_id = operator_selected_target_id_;
  selected_target_msg_.operator_lock_active = operator_lock_active_;

  selected_target_pub_->publish(selected_target_msg_);
  log_manager_->logInfo("Active target selected: ID " + std::to_string(target.target_id) + " by " + selected_by);
}

void MissionManagerNode::clearActiveTarget(const std::string & selected_by)
{
  active_target_id_ = 0U;

  selected_target_msg_.header.stamp = now();
  selected_target_msg_.header.frame_id = "";
  selected_target_msg_.interface_version = kInterfaceVersion;
  selected_target_msg_.target_id = 0U;
  selected_target_msg_.class_id = 0U;
  selected_target_msg_.confidence = 0.0f;
  selected_target_msg_.valid = false;
  selected_target_msg_.selected_by = selected_by;
  selected_target_msg_.operator_selected_target_id = operator_selected_target_id_;
  selected_target_msg_.operator_lock_active = operator_lock_active_;

  selected_target_pub_->publish(selected_target_msg_);
  log_manager_->logInfo("Active target cleared by " + selected_by);
}

void MissionManagerNode::publishSystemEvent(uint32_t event_type, uint32_t target_id, const std::string & description)
{
  system_event_msg_.header.stamp = now();
  system_event_msg_.interface_version = kInterfaceVersion;
  system_event_msg_.event_type = event_type;
  system_event_msg_.target_id = target_id;
  system_event_msg_.source_node = get_name();
  system_event_msg_.description = description;

  system_event_pub_->publish(system_event_msg_);
}

bool MissionManagerNode::isHistoryFreshLocked(const messages::msg::TargetHistory & history, const rclcpp::Time & now_time) const
{
  const rclcpp::Time stamp(history.header.stamp);
  if (stamp.nanoseconds() == 0) {
    return false;
  }
  return (now_time - stamp).seconds() <= max_target_age_;
}

std::optional<messages::msg::TargetHistory> MissionManagerNode::getHistoryLocked(uint32_t target_id) const
{
  const auto it = target_histories_.find(target_id);
  if (it == target_histories_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void MissionManagerNode::evaluateMission()
{
  std::lock_guard<std::mutex> lock(data_mutex_);

  if (!action_manager_) {
    action_manager_ = std::make_unique<ActionManager>(shared_from_this());
  }
  if (!health_manager_) {
    health_manager_ = std::make_unique<HealthManager>(shared_from_this());
  }

  const auto current_time = now();
  const auto current_state = state_machine_.getCurrentState().current_state;

  // Choose the best candidate among all tracked targets using the scoring strategy
  const auto best_target = target_selector_.selectBestTarget(latest_tracked_targets_, target_histories_, minimum_confidence_, max_target_age_, current_time);

  if (current_state == StateMachine::IDLE) {
    if (validation_follow_mode_) {
      if (is_startup_) {
        is_startup_ = false;
      }
      if (active_target_id_ == 0U) {
        clearActiveTarget("operator");
      }
      return;
    }

    if (operator_cleared_) {
      // Stay in IDLE indefinitely after operator clears mission, until a manual target selection is received
      if (active_target_id_ == 0U) {
        clearActiveTarget("operator");
      }
      return;
    }

    if (is_startup_) {
      is_startup_ = false;
      if (enable_auto_selection_ && best_target.has_value()) {
        selectActiveTarget(*best_target, "auto");
        active_target_last_seen_ = current_time;
        transitionTo(StateMachine::TRACK, EventID::TRACK_CREATED, best_target->target_id, "Mission started, tracking target");
      } else {
        lost_target_since_ = current_time;
        transitionTo(StateMachine::SEARCH, EventID::SEARCH_STARTED, 0U, "Mission started, entering SEARCH");
      }
      return;
    }

    // After startup, stay in IDLE unless operator selects target or auto-selection triggers and detects a target
    if (enable_auto_selection_ && best_target.has_value()) {
      selectActiveTarget(*best_target, "auto");
      active_target_last_seen_ = current_time;
      transitionTo(StateMachine::TRACK, EventID::TRACK_CREATED, best_target->target_id, "Automatic target selected, entering TRACK");
    }
    
    // Continuously publish empty target if idle
    if (active_target_id_ == 0U) {
      clearActiveTarget("auto");
    }
    return;
  }

  if (current_state == StateMachine::TRACK) {
    if (locked_target_active_) {
      // 1. Try to find the locked target ID
      auto locked_it = std::find_if(latest_tracked_targets_.begin(), latest_tracked_targets_.end(),
        [this](const messages::msg::TrackedTarget & t) {
          return t.target_id == locked_target_id_;
        });

      if (locked_it != latest_tracked_targets_.end()) {
        // Locked target is active and tracked: update last known position/time
        if (locked_target_was_lost_) {
          std::cout << "[LOCKED] target=" << locked_target_id_ << " reacquired\n";
          log_manager_->logInfo("[LOCKED] target=" + std::to_string(locked_target_id_) + " reacquired");
          locked_target_was_lost_ = false;
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "[LOCKED] target=%u visible", locked_target_id_);
        locked_target_last_position_ = locked_it->position;
        locked_target_last_seen_ = current_time;
        active_target_last_seen_ = current_time;
      } else {
        locked_target_was_lost_ = true;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "[LOCKED] target=%u temporarily lost — retaining lock", locked_target_id_);
      }
    }

    // Check if the current active target is still tracked
    auto active_it = std::find_if(latest_tracked_targets_.begin(), latest_tracked_targets_.end(),
      [this](const messages::msg::TrackedTarget & t) {
        return t.target_id == active_target_id_;
      });

    bool active_fresh = false;
    if (active_it != latest_tracked_targets_.end() && active_it->confidence >= minimum_confidence_) {
      const auto history = getHistoryLocked(active_target_id_);
      if (!history.has_value() || isHistoryFreshLocked(*history, current_time)) {
        active_fresh = true;
      }
    }

    if (!active_fresh) {
      if (validation_follow_mode_) {
        // Under validation follow mode, do not time out or transition to SEARCH.
        // Maintain TRACK state and wait for target to reappear or operator selection.
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "Active target ID %u temporarily lost. Holding TRACK state in validation mode.",
          active_target_id_);
        
        // Keep publishing the selected target message with last known info
        selected_target_msg_.header.stamp = now();
        selected_target_msg_.operator_selected_target_id = operator_selected_target_id_;
        selected_target_msg_.operator_lock_active = operator_lock_active_;
        selected_target_pub_->publish(selected_target_msg_);
        return;
      }

      // Active target not fresh/detected in this frame. Check track lost timeout.
      double time_since_seen = (current_time - active_target_last_seen_).seconds();
      if (time_since_seen >= track_lost_timeout_) {
        // Active target lost!
        lost_target_since_ = current_time;
        uint32_t lost_id = active_target_id_;
        if (operator_lock_active_) {
          std::cout << "[TIMEOUT] target=" << lost_id << " lost after " << track_lost_timeout_ << "s timeout -> transition to SEARCH\n";
          operator_lock_active_ = false;
          operator_selected_target_id_ = 0U;
          locked_target_active_ = false;
          locked_target_id_ = 0U;
          locked_target_was_lost_ = false;
          clearActiveTarget("operator");
        } else {
          clearActiveTarget("auto");
        }
        transitionTo(StateMachine::SEARCH, EventID::TARGET_LOST, lost_id, "Tracking lost, entering SEARCH");
        return;
      } else {
        // Hold TRACK state, log countdown
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "Active target ID %u temporarily lost. Holding TRACK state%s",
          active_target_id_, operator_lock_active_ ? " (operator locked)" : "");
        
        // Refresh publication of the selected target details using its last known state in DB if possible
        if (active_it != latest_tracked_targets_.end()) {
          selectActiveTarget(*active_it, operator_lock_active_ ? "operator" : "auto");
        } else {
          // Keep publishing the selected target message with last known info
          selected_target_msg_.header.stamp = now();
          selected_target_msg_.operator_selected_target_id = operator_selected_target_id_;
          selected_target_msg_.operator_lock_active = operator_lock_active_;
          selected_target_pub_->publish(selected_target_msg_);
        }
        return;
      }
    }

    // Target is fresh.
    active_target_last_seen_ = current_time;

    // If auto-selection is enabled, check if a better target has higher confidence
    if (!validation_follow_mode_ && enable_auto_selection_ && !operator_lock_active_ && best_target.has_value() && best_target->target_id != active_target_id_) {
      selectActiveTarget(*best_target, "auto");
      active_target_last_seen_ = current_time;
      transitionTo(StateMachine::TRACK, EventID::TARGET_SELECTED, best_target->target_id, "Switched active target to ID " + std::to_string(best_target->target_id));
    } else {
      // Refresh publication of the selected target details
      if (active_it != latest_tracked_targets_.end()) {
        selectActiveTarget(*active_it, operator_lock_active_ ? "operator" : "auto");
      }
    }
    return;
  }

  if (current_state == StateMachine::SEARCH) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "[SEARCH] active target: NONE");
    // Transition to TRACK if target is reacquired (if auto selection is on or it's the operator-selected target)
    if (best_target.has_value()) {
      if (enable_auto_selection_ || (operator_lock_active_ && best_target->target_id == operator_selected_target_id_)) {
        selectActiveTarget(*best_target, operator_lock_active_ ? "operator" : "auto");
        active_target_last_seen_ = current_time;
        transitionTo(StateMachine::TRACK, EventID::TARGET_REACQUIRED, best_target->target_id, "Target reacquired, entering TRACK");
        return;
      }
    }

    // Remain SEARCH even if search_timeout is exceeded (as per rules)
    if ((current_time - lost_target_since_).seconds() >= search_timeout_) {
      // Do nothing, remain SEARCH state (log occasionally if needed)
      RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000, "Search timeout exceeded, remaining in SEARCH state");
    }

    // Continuously publish empty target if search is active but target not found
    clearActiveTarget("auto");
  }
}

void MissionManagerNode::publishHeartbeatAndHealth()
{
  if (health_manager_) {
    health_manager_->publishHeartbeat();
    health_manager_->publishHealth();
  }

  // Publish MissionState continuously
  RCLCPP_INFO(get_logger(), "Publishing state message: current_state=%u", state_machine_.getCurrentState().current_state);
  mission_state_pub_->publish(state_machine_.getCurrentState());
}

rcl_interfaces::msg::SetParametersResult MissionManagerNode::onSetParameters(const std::vector<rclcpp::Parameter>& parameters)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";

  for (const auto& param : parameters) {
    if (param.get_name() == "desired_follow_distance") {
      desired_follow_distance_ = param.as_double();
      log_manager_->logInfo("Parameter desired_follow_distance dynamically updated to: " + std::to_string(desired_follow_distance_));
      
      // If we are currently tracking, re-send the follow goal with the new distance
      if (state_machine_.getCurrentState().current_state == StateMachine::TRACK && action_manager_) {
        log_manager_->logInfo("Active tracking session: re-sending follow goal with new distance " + std::to_string(desired_follow_distance_));
        action_manager_->sendFollowGoal(active_target_id_, static_cast<float>(desired_follow_distance_));
      }
    } else if (param.get_name() == "search_radius") {
      search_radius_ = param.as_double();
    } else if (param.get_name() == "search_timeout") {
      search_timeout_ = param.as_double();
    } else if (param.get_name() == "minimum_confidence") {
      minimum_confidence_ = param.as_double();
    } else if (param.get_name() == "max_target_age") {
      max_target_age_ = param.as_double();
    } else if (param.get_name() == "track_lost_timeout") {
      track_lost_timeout_ = param.as_double();
    }
  }
  return result;
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionManagerNode>());
  rclcpp::shutdown();
  return 0;
}
