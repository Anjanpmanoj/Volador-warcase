#pragma once

#include "messages/msg/velocity_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include <string>

namespace px4_interface
{

class CommandValidator
{
public:
    CommandValidator() = default;

    void configure(double max_velocity, double max_yaw_rate, 
                   double minimum_altitude, double maximum_altitude,
                   double command_timeout);

    bool validate(const messages::msg::VelocityCommand& cmd, 
                  const rclcpp::Time& now, 
                  std::string& rejection_reason) const;

    void clamp(messages::msg::VelocityCommand& cmd, double current_altitude) const;

private:
    double max_velocity_ = 5.0;
    double max_yaw_rate_ = 1.0;
    double minimum_altitude_ = 2.0;
    double maximum_altitude_ = 25.0;
    double command_timeout_ = 0.5;
};

} // namespace px4_interface
