#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <cmath>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "messages/msg/velocity_command.hpp"
#include "messages/msg/mission_state.hpp"
#include "messages/msg/selected_target.hpp"
#include "messages/msg/tracked_target_array.hpp"
#include "messages/msg/search_command.hpp"

#include "navigation_controller/search_controller.hpp"
#include "navigation_controller/safety_manager.hpp"
#include "navigation_controller/command_limiter.hpp"
#include "navigation_controller/event_manager.hpp"
#include "navigation_controller/log_manager.hpp"
#include "navigation_controller/health_manager.hpp"

namespace navigation_controller
{

// 1. Visibility Controller
class VisibilityController
{
public:
    void compute(double search_yaw_rate, double& cmd_vx, double& cmd_vy, double& cmd_vz, double& cmd_yaw_rate)
    {
        cmd_vx = 0.0;
        cmd_vy = 0.0;
        cmd_vz = 0.0;
        cmd_yaw_rate = search_yaw_rate;
    }
};

// 2. Image Centering Controller
class ImageCenteringController
{
public:
    void compute(double error_x, double kp_yaw_image, double center_threshold, double& cmd_vx, double& cmd_vy, double& cmd_vz, double& cmd_yaw_rate)
    {
        cmd_vx = 0.0;
        cmd_vy = 0.0;
        cmd_vz = 0.0;
        if (std::abs(error_x) >= center_threshold)
        {
            cmd_yaw_rate = -kp_yaw_image * error_x;
        }
        else
        {
            cmd_yaw_rate = 0.0;
        }
    }
};

// 3. Distance Controller
class DistanceController
{
public:
    DistanceController() : prev_distance_error_(0.0), has_prev_(false) {}

    void reset()
    {
        prev_distance_error_ = 0.0;
        has_prev_ = false;
    }

    void compute(
        double current_distance,
        double desired_distance,
        double error_x,
        double center_threshold,
        double kp_distance,
        double kd_distance,
        double dt,
        double& cmd_vx)
    {
        double distance_error = current_distance - desired_distance;
        if (current_distance <= desired_distance)
        {
            cmd_vx = 0.0;
        }
        else
        {
            double deriv_error = 0.0;
            if (dt > 1.0e-5 && has_prev_)
            {
                deriv_error = (distance_error - prev_distance_error_) / dt;
            }
            prev_distance_error_ = distance_error;
            has_prev_ = true;

            double base_vx = kp_distance * distance_error + kd_distance * deriv_error;
            
            // Scaled based on centering error
            double scale = 1.0 - (std::abs(error_x) / center_threshold);
            scale = std::max(0.0, std::min(1.0, scale));
            cmd_vx = base_vx * scale;
        }
    }

private:
    double prev_distance_error_{0.0};
    bool has_prev_{false};
};

class NavigationControllerNode : public rclcpp::Node
{
public:

    NavigationControllerNode();
    ~NavigationControllerNode();

private:

    // Controllers
    VisibilityController visibility_controller_;
    ImageCenteringController image_centering_controller_;
    DistanceController distance_controller_;
    SearchController search_controller_;

    // Managers
    SafetyManager safety_manager_;
    CommandLimiter command_limiter_;
    std::unique_ptr<EventManager> event_manager_;
    std::unique_ptr<LogManager> log_manager_;
    std::unique_ptr<HealthManager> health_manager_;

    // Subscribers
    rclcpp::Subscription<messages::msg::MissionState>::SharedPtr
        mission_state_sub_;

    rclcpp::Subscription<messages::msg::SelectedTarget>::SharedPtr
        selected_target_sub_;

    rclcpp::Subscription<messages::msg::TrackedTargetArray>::SharedPtr
        tracked_targets_sub_;

    rclcpp::Subscription<messages::msg::VelocityCommand>::SharedPtr
        follow_command_sub_;

    rclcpp::Subscription<messages::msg::SearchCommand>::SharedPtr
        search_command_sub_;

    // Publishers
    rclcpp::Publisher<messages::msg::VelocityCommand>::SharedPtr
        vehicle_command_pub_;

    // Timers
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr health_timer_;

    // TF Listener
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Parameters
    double publish_rate_;
    double follow_distance_;
    double max_velocity_;
    double max_yaw_rate_;
    double search_yaw_rate_;
    double follow_gain_;
    double yaw_gain_;
    double hover_altitude_;

    // Standoff stopping hysteresis
    bool is_stopped_at_standoff_{false};
    double resume_margin_{1.0};

    // Standoff Follow Parameters
    double desired_follow_distance_;
    double minimum_distance_;
    double maximum_distance_;
    double max_forward_speed_;
    double max_lateral_speed_;
    double max_vertical_speed_;
    double distance_tolerance_;
    double recovery_timeout_;
    double kp_distance_;
    double kd_distance_;
    double kp_lateral_;
    double kp_yaw_;
    double kp_vertical_;
    double min_altitude_;
    double max_altitude_;
    double center_threshold_;
    double kp_yaw_image_;
    double minimum_confidence_;
    bool validation_follow_mode_{false};
    double min_radius_;
    double max_radius_;
    double desired_view_angle_deg_;

    // Target tracking recovery / extrapolation state
    rclcpp::Time last_target_seen_time_{0, 0, RCL_ROS_TIME};
    geometry_msgs::msg::Vector3 last_known_target_velocity_;
    std::string transition_reason_{"Initial state"};

    // State Variables
    std::mutex data_mutex_;
    messages::msg::MissionState mission_state_;
    bool mission_state_received_{false};

    messages::msg::SelectedTarget selected_target_;
    bool selected_target_received_{false};

    messages::msg::TrackedTargetArray tracked_targets_;
    bool tracked_targets_received_{false};

    messages::msg::VelocityCommand latest_follow_command_;
    rclcpp::Time last_follow_command_time_{0, 0, RCL_ROS_TIME};

    messages::msg::SearchCommand latest_search_command_;
    rclcpp::Time last_search_command_time_{0, 0, RCL_ROS_TIME};

    bool target_currently_acquired_{false};
    uint32_t last_selected_target_id_{0};
    
    // Track active controller state
    std::string last_active_controller_{"None"};
    std::string last_event_state_{"INIT"};

    messages::msg::VelocityCommand previous_output_cmd_;
    rclcpp::Time last_control_time_{0};
    bool first_control_loop_{true};

    // Camera Intrinsic Parameters
    double camera_fx_{270.0};
    double camera_fy_{270.0};
    double camera_cx_{320.0};
    double camera_cy_{240.0};

    // Callbacks
    void missionStateCallback(const messages::msg::MissionState::SharedPtr msg);
    void selectedTargetCallback(const messages::msg::SelectedTarget::SharedPtr msg);
    void trackedTargetsCallback(const messages::msg::TrackedTargetArray::SharedPtr msg);
    void followCommandCallback(const messages::msg::VelocityCommand::SharedPtr msg);
    void searchCommandCallback(const messages::msg::SearchCommand::SharedPtr msg);

    void controlLoop();
    void validateParams();
};

} // namespace navigation_controller
