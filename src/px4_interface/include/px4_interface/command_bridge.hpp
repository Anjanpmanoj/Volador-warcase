#pragma once

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "messages/msg/velocity_command.hpp"

namespace px4_interface
{

class CommandBridge
{
public:

    explicit CommandBridge(rclcpp::Node* node);

    void updateCommand(const messages::msg::VelocityCommand& cmd);

    void publishToMavros();

    void getCommand(double& vx, double& vy, double& vz, double& yaw_rate) const;

private:

    rclcpp::Node* node_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr mavros_cmd_pub_;

    double vx_;
    double vy_;
    double vz_;
    double yaw_rate_;
};

} // namespace px4_interface
