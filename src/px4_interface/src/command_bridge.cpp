#include "px4_interface/command_bridge.hpp"

namespace px4_interface
{

CommandBridge::CommandBridge(rclcpp::Node* node)
: node_(node),
  vx_(0.0), vy_(0.0), vz_(0.0), yaw_rate_(0.0)
{
    mavros_cmd_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
        "/mavros/setpoint_velocity/cmd_vel_unstamped",
        10);
}

void CommandBridge::updateCommand(const messages::msg::VelocityCommand& cmd)
{
    vx_ = cmd.linear_x;
    vy_ = cmd.linear_y;
    vz_ = cmd.linear_z;
    yaw_rate_ = cmd.angular_yaw;
}

void CommandBridge::publishToMavros()
{
    geometry_msgs::msg::Twist twist;
    twist.linear.x = vx_;
    twist.linear.y = vy_;
    twist.linear.z = vz_;
    twist.angular.x = 0.0;
    twist.angular.y = 0.0;
    twist.angular.z = yaw_rate_;
    mavros_cmd_pub_->publish(twist);
}

void CommandBridge::getCommand(double& vx, double& vy, double& vz, double& yaw_rate) const
{
    vx = vx_;
    vy = vy_;
    vz = vz_;
    yaw_rate = yaw_rate_;
}

} // namespace px4_interface
