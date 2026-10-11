#pragma once

#include <cmath>
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "messages/msg/tracked_target.hpp"

namespace follow_controller
{

/// Decoupled perception and target-state estimation module.
/// Maintains a smooth, filtered estimate of target 3D world position, velocity,
/// and image bounding box projections. Suppresses detection jitter.
class TargetStateEstimator
{
public:
    TargetStateEstimator();

    void init(
        double pos_alpha = 0.25,
        double vel_alpha = 0.20,
        double pixel_alpha = 0.25,
        double pos_jitter_deadband_m = 0.15,
        double pixel_jitter_deadband_px = 5.0);

    void setParameters(
        double pos_alpha,
        double vel_alpha,
        double pixel_alpha,
        double pos_jitter_deadband_m,
        double pixel_jitter_deadband_px);

    void reset();

    /// Update target state using raw/latest observation from perception.
    void updateObservation(
        const geometry_msgs::msg::Point& obs_pos,
        const geometry_msgs::msg::Vector3& obs_vel,
        double pixel_x,
        double pixel_y,
        const rclcpp::Time& stamp);

    /// Predict state forward when observation is missing/delayed.
    void predict(const rclcpp::Time& stamp);

    // Getters
    bool isValid() const { return valid_; }
    const geometry_msgs::msg::Point& getFilteredPosition() const { return filtered_position_; }
    const geometry_msgs::msg::Vector3& getFilteredVelocity() const { return filtered_velocity_; }
    double getFilteredPixelX() const { return filtered_pixel_x_; }
    double getFilteredPixelY() const { return filtered_pixel_y_; }
    const rclcpp::Time& getLastUpdateTime() const { return last_update_time_; }

private:
    bool valid_{false};
    geometry_msgs::msg::Point filtered_position_{};
    geometry_msgs::msg::Vector3 filtered_velocity_{};
    double filtered_pixel_x_{320.0};
    double filtered_pixel_y_{240.0};
    rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};

    double pos_alpha_{0.25};
    double vel_alpha_{0.20};
    double pixel_alpha_{0.25};
    double pos_jitter_deadband_m_{0.15};
    double pixel_jitter_deadband_px_{5.0};
};

} // namespace follow_controller
