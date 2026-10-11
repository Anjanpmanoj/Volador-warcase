#pragma once

#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <map>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "messages/action/follow_target.hpp"
#include "messages/msg/target_history.hpp"
#include "messages/msg/target_state.hpp"
#include "messages/msg/target_state_array.hpp"
#include "messages/msg/observation_point.hpp"
#include "messages/msg/mission_state.hpp"
#include "messages/msg/selected_target.hpp"
#include "messages/msg/velocity_command.hpp"

#include "follow_controller/geometry_manager.hpp"

#include "follow_controller/target_state_estimator.hpp"
#include "follow_controller/observation_planner.hpp"
#include "follow_controller/trajectory_generator.hpp"
#include "follow_controller/velocity_controller.hpp"
#include "follow_controller/yaw_controller.hpp"
#include "follow_controller/event_manager.hpp"
#include "follow_controller/log_manager.hpp"
#include "follow_controller/health_manager.hpp"

namespace follow_controller
{

enum class GuidanceState
{
    IDLE,
    SEARCH,
    TARGET_SELECTED,
    APPROACH,
    HOLD_STANDOFF,
    REPOSITION,
    TRACK_MOVING_TARGET,
    TARGET_LOST
};

class FollowControllerNode : public rclcpp::Node
{
public:

    FollowControllerNode();
    ~FollowControllerNode();

private:

    using FollowTarget = messages::action::FollowTarget;

    using GoalHandleFollowTarget =
        rclcpp_action::ServerGoalHandle<FollowTarget>;

    GeometryManager geometry_manager_;

    TargetStateEstimator target_state_estimator_;

    ObservationPlanner observation_planner_;

    TrajectoryGenerator trajectory_generator_;

    VelocityController velocity_controller_;

    YawController yaw_controller_;

    std::unique_ptr<EventManager> event_manager_;

    std::unique_ptr<LogManager> log_manager_;

    std::unique_ptr<HealthManager> health_manager_;

    // Subscribers
    rclcpp::Subscription<messages::msg::SelectedTarget>::SharedPtr
        selected_target_sub_;

    rclcpp::Subscription<messages::msg::TargetState>::SharedPtr
        target_state_sub_;

    rclcpp::Subscription<messages::msg::MissionState>::SharedPtr
        mission_state_sub_;

    // Publishers
    rclcpp::Publisher<messages::msg::VelocityCommand>::SharedPtr
        follow_command_pub_;

    rclcpp::Publisher<messages::msg::ObservationPoint>::SharedPtr
        observation_point_pub_;

    rclcpp::Publisher<messages::msg::TargetState>::SharedPtr
        target_state_pub_;

    // Action Server
    rclcpp_action::Server<FollowTarget>::SharedPtr
        follow_target_server_;

    // Timers
    rclcpp::TimerBase::SharedPtr
        health_timer_;

    // Parameters
    double kp_;
    double ki_;
    double kd_;
    double max_velocity_;
    double max_yaw_rate_;

    /// Desired horizontal stand-off distance to the target [m].
    double desired_standoff_distance_;

    /// Desired depression (viewing) angle from horizontal toward the target [deg].
    double desired_view_angle_deg_;

    // Parameters for Image Centering Controller
    double kp_yaw_image_;
    double yaw_deadband_outer_;
    double yaw_deadband_inner_;
    double yaw_smooth_factor_;

    double kp_vy_image_;
    double kp_vz_image_;
    double deadband_x_;
    double deadband_y_;
    double vel_smooth_factor_;

    // Runtime-configurable visual servoing & smoothing parameters
    double desired_target_size_{0.12};
    double max_acceleration_{2.0};
    double image_deadband_{20.0};
    double yaw_gain_{0.005};
    double altitude_gain_{0.005};
    double smoothing_factor_{0.20};
    double feedforward_gain_{0.50};
    double bbox_size_smooth_alpha_{0.25};
    double recovery_yaw_tau_{0.566667};

    // Filtering & Trajectory parameters
    double target_pos_alpha_{0.25};
    double target_vel_alpha_{0.20};
    double pos_jitter_deadband_{0.15};
    double pixel_jitter_deadband_{5.0};
    double trajectory_wn_{2.0};
    double trajectory_zeta_{1.0};
    double min_radius_{5.0};
    double max_radius_{50.0};
    std::string follow_mode_{"follow"};
    double approach_speed_{2.0};
    double approach_threshold_{1.5};
    double recovery_timeout_{5.0};
    double target_acquisition_grace_period_{1.5};
    double side_offset_angle_deg_{0.0};

    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
    rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter>& parameters);

    // Thread management
    std::thread follow_thread_;
    std::atomic<bool> follow_active_{false};
    std::shared_ptr<std::atomic<bool>> current_active_flag_;

    // State
    std::mutex state_mutex_;
    uint32_t current_selected_target_id_{0};
    bool target_selected_valid_{false};
    std::map<uint32_t, messages::msg::TargetState> target_states_;
    double last_valid_observation_bearing_{0.0};
    bool has_valid_observation_bearing_{false};
    double smoothed_vx_{0.0};
    double smoothed_vy_{0.0};
    double smoothed_vz_{0.0};
    double smoothed_yaw_{0.0};
    double smoothed_bbox_size_{0.0};

    GuidanceState guidance_state_{GuidanceState::IDLE};

    void transitionTo(GuidanceState new_state, const std::string& reason);
    static std::string stateToString(GuidanceState state);

    void selectedTargetCallback(
        const messages::msg::SelectedTarget::SharedPtr msg);

    void targetStateCallback(
        const messages::msg::TargetState::SharedPtr msg);

    void missionStateCallback(
        const messages::msg::MissionState::SharedPtr msg);

    rclcpp_action::GoalResponse handleGoal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const FollowTarget::Goal> goal);

    rclcpp_action::CancelResponse handleCancel(
        const std::shared_ptr<GoalHandleFollowTarget> goal_handle);

    void handleAccepted(
        const std::shared_ptr<GoalHandleFollowTarget> goal_handle);

    void execute(
        const std::shared_ptr<GoalHandleFollowTarget> goal_handle);

    void followThreadFunc(
        const std::shared_ptr<GoalHandleFollowTarget> goal_handle,
        std::shared_ptr<std::atomic<bool>> active_flag);

    /// Compute the desired altitude above the target for a given horizontal
    /// stand-off distance and depression angle.
    static double computeDesiredAltitude(double standoff_dist, double view_angle_deg);
};

} // namespace follow_controller
