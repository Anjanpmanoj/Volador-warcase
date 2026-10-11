#pragma once

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "px4_interface/msg/telemetry_state.hpp"

namespace px4_interface
{

class TelemetryBridge
{
public:

    explicit TelemetryBridge(rclcpp::Node* node);

    void updateFromTelemetry(
        const geometry_msgs::msg::Point& pos,
        const geometry_msgs::msg::Vector3& vel,
        double heading,
        double battery,
        const std::string& mode);

    void updateMock(
        double cmd_vx,
        double cmd_vy,
        double cmd_vz,
        double cmd_yaw_rate,
        double dt);

    px4_interface::msg::TelemetryState getTelemetryState();

    void broadcastTransform();

private:

    rclcpp::Node* node_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    double x_;
    double y_;
    double z_;
    double vx_;
    double vy_;
    double vz_;
    double heading_;
    double battery_;
    std::string mode_;
};

} // namespace px4_interface
