#include "px4_interface/telemetry_publisher.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <cmath>

namespace px4_interface
{

TelemetryPublisher::TelemetryPublisher(rclcpp::Node* node)
: node_(node)
{
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

    telemetry_pub_ = node_->create_publisher<px4_interface::msg::TelemetryState>(
        "/telemetry/state", 10);
}

void TelemetryPublisher::updateMock(double cmd_vx, double cmd_vy, double cmd_vz,
                                    double cmd_yaw_rate, double dt)
{
    if (dt <= 0.0) { return; }

    // Rotate body-frame velocities into world frame using current heading
    double vx_world = cmd_vx * std::cos(heading_) - cmd_vy * std::sin(heading_);
    double vy_world = cmd_vx * std::sin(heading_) + cmd_vy * std::cos(heading_);
    double vz_world = cmd_vz;

    // Simple Euler integration
    x_ += vx_world * dt;
    y_ += vy_world * dt;
    z_ += vz_world * dt;
    heading_ += cmd_yaw_rate * dt;

    // Clamp z to a minimal floor (mock safety)
    if (z_ < 0.0) { z_ = 0.0; }

    // Normalize heading to [-pi, pi]
    while (heading_ >  M_PI) { heading_ -= 2.0 * M_PI; }
    while (heading_ < -M_PI) { heading_ += 2.0 * M_PI; }

    vx_ = vx_world;
    vy_ = vy_world;
    vz_ = vz_world;

    // Simulate battery drain
    battery_ -= 0.002 * dt;
    if (battery_ < 0.0) { battery_ = 0.0; }

    // First real mock tick means state is initialized
    pose_initialized_ = true;

    // Update orientation quaternion for mock mode (pure yaw)
    qx_ = 0.0;
    qy_ = 0.0;
    qz_ = std::sin(heading_ / 2.0);
    qw_ = std::cos(heading_ / 2.0);
}

void TelemetryPublisher::updatePosition(const geometry_msgs::msg::Point& pos, const geometry_msgs::msg::Quaternion& q)
{
    x_ = pos.x;
    y_ = pos.y;
    z_ = pos.z;
    qx_ = q.x;
    qy_ = q.y;
    qz_ = q.z;
    qw_ = q.w;

    // Extract heading (yaw) from quaternion
    heading_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    pose_initialized_ = true;
}

void TelemetryPublisher::updateVelocity(const geometry_msgs::msg::Vector3& vel)
{
    vx_ = vel.x;
    vy_ = vel.y;
    vz_ = vel.z;
}

void TelemetryPublisher::updateBattery(double battery)
{
    battery_ = battery;
}

void TelemetryPublisher::updateMode(const std::string& mode)
{
    mode_ = mode;
}

void TelemetryPublisher::publish()
{
    auto msg = getState();
    telemetry_pub_->publish(msg);
    broadcastTransform();
}

px4_interface::msg::TelemetryState TelemetryPublisher::getState() const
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
    msg.heading  = static_cast<float>(heading_);
    msg.battery_percentage = static_cast<float>(battery_);
    msg.vehicle_mode = mode_;

    return msg;
}

void TelemetryPublisher::broadcastTransform()
{
    // Suppress broadcast until a real (MAVROS or first mock) pose has been received
    if (!pose_initialized_) { return; }
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp    = node_->now();
    t.header.frame_id = "world";
    t.child_frame_id  = "base_link";

    t.transform.translation.x = x_;
    t.transform.translation.y = y_;
    t.transform.translation.z = z_;

    // Full 3D orientation quaternion
    t.transform.rotation.x = qx_;
    t.transform.rotation.y = qy_;
    t.transform.rotation.z = qz_;
    t.transform.rotation.w = qw_;

    tf_broadcaster_->sendTransform(t);
}

} // namespace px4_interface
