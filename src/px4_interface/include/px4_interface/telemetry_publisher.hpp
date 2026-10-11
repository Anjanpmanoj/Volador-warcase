#pragma once

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "px4_interface/msg/telemetry_state.hpp"

#include <memory>
#include <string>

namespace px4_interface
{

class TelemetryPublisher
{
public:
    explicit TelemetryPublisher(rclcpp::Node* node);

    // Called each cycle when use_mock=true, integrates commanded velocities
    void updateMock(double cmd_vx, double cmd_vy, double cmd_vz,
                    double cmd_yaw_rate, double dt);

    // Called from MAVROS telemetry callbacks (use_mock=false)
    void updatePosition(const geometry_msgs::msg::Point& pos, const geometry_msgs::msg::Quaternion& q);
    void updateVelocity(const geometry_msgs::msg::Vector3& vel);
    void updateBattery(double battery);
    void updateMode(const std::string& mode);

    // Publish /telemetry/state and broadcast TF world->base_link
    void publish();

    px4_interface::msg::TelemetryState getState() const;

private:
    void broadcastTransform();

    rclcpp::Node* node_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::Publisher<px4_interface::msg::TelemetryState>::SharedPtr telemetry_pub_;

    // Internal state
    double x_{0.0};
    double y_{0.0};
    double z_{10.0};   // Start at safe altitude
    double vx_{0.0};
    double vy_{0.0};
    double vz_{0.0};
    double heading_{0.0};
    double qx_{0.0};
    double qy_{0.0};
    double qz_{0.0};
    double qw_{1.0};
    double battery_{1.0};
    std::string mode_{"OFFBOARD"};

    // Guard: do not broadcast TF until at least one real pose has been received
    bool pose_initialized_{false};
};

} // namespace px4_interface
