#include "px4_interface/telemetry_bridge.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <cmath>

namespace px4_interface
{

TelemetryBridge::TelemetryBridge(rclcpp::Node* node)
: node_(node),
  x_(0.0), y_(0.0), z_(10.0), // Start drone at safe 10.0m altitude
  vx_(0.0), vy_(0.0), vz_(0.0),
  heading_(0.0), battery_(1.0),
  mode_("OFFBOARD")
{
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
}

void TelemetryBridge::updateFromTelemetry(
    const geometry_msgs::msg::Point& pos,
    const geometry_msgs::msg::Vector3& vel,
    double heading,
    double battery,
    const std::string& mode)
{
    x_ = pos.x;
    y_ = pos.y;
    z_ = pos.z;
    vx_ = vel.x;
    vy_ = vel.y;
    vz_ = vel.z;
    heading_ = heading;
    battery_ = battery;
    mode_ = mode;
}

void TelemetryBridge::updateMock(
    double cmd_vx,
    double cmd_vy,
    double cmd_vz,
    double cmd_yaw_rate,
    double dt)
{
    if (dt <= 0.0)
    {
        return;
    }

    // Convert commanded velocities in body frame (base_link) to world frame (world)
    // vx is forward, vy is lateral left/right, vz is vertical
    double vx_world = cmd_vx * std::cos(heading_) - cmd_vy * std::sin(heading_);
    double vy_world = cmd_vx * std::sin(heading_) + cmd_vy * std::cos(heading_);
    double vz_world = cmd_vz;

    // Simulate kinematics (simple integrator)
    x_ += vx_world * dt;
    y_ += vy_world * dt;
    z_ += vz_world * dt;
    heading_ += cmd_yaw_rate * dt;

    // Normalize heading to [-pi, pi]
    if (heading_ > M_PI) heading_ -= 2.0 * M_PI;
    if (heading_ < -M_PI) heading_ += 2.0 * M_PI;

    // Simulate velocities
    vx_ = vx_world;
    vy_ = vy_world;
    vz_ = vz_world;

    // Simulate battery decay (slowly drain battery)
    battery_ -= 0.002 * dt;
    if (battery_ < 0.0)
    {
        battery_ = 0.0;
    }
}

px4_interface::msg::TelemetryState TelemetryBridge::getTelemetryState()
{
    px4_interface::msg::TelemetryState msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = "world";
    msg.interface_version = 1;

    msg.position.x = x_;
    msg.position.y = y_;
    msg.position.z = z_;

    msg.velocity.x = vx_;
    msg.velocity.y = vy_;
    msg.velocity.z = vz_;

    msg.altitude = z_;
    msg.heading = heading_;
    msg.battery_percentage = battery_;
    msg.vehicle_mode = mode_;

    return msg;
}

void TelemetryBridge::broadcastTransform()
{
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = node_->now();
    t.header.frame_id = "world";
    t.child_frame_id = "base_link";

    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.translation.z = z_;

    // Generate yaw quaternion
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = std::sin(heading_ / 2.0);
    t.transform.rotation.w = std::cos(heading_ / 2.0);

    tf_broadcaster_->sendTransform(t);
}

} // namespace px4_interface
