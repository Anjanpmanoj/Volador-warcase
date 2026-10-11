#include "px4_interface/command_validator.hpp"
#include <cmath>

namespace px4_interface
{

void CommandValidator::configure(double max_velocity, double max_yaw_rate, 
                                 double minimum_altitude, double maximum_altitude,
                                 double command_timeout)
{
    max_velocity_ = max_velocity;
    max_yaw_rate_ = max_yaw_rate;
    minimum_altitude_ = minimum_altitude;
    maximum_altitude_ = maximum_altitude;
    command_timeout_ = command_timeout;
}

bool CommandValidator::validate(const messages::msg::VelocityCommand& cmd, 
                              const rclcpp::Time& now, 
                              std::string& rejection_reason) const
{
    // 1. Frame ID validation
    if (cmd.header.frame_id != "base_link")
    {
        rejection_reason = "Invalid frame_id '" + cmd.header.frame_id + "' (expected 'base_link')";
        return false;
    }

    // 2. NaN & Infinity validation
    if (std::isnan(cmd.linear_x) || std::isinf(cmd.linear_x) ||
        std::isnan(cmd.linear_y) || std::isinf(cmd.linear_y) ||
        std::isnan(cmd.linear_z) || std::isinf(cmd.linear_z) ||
        std::isnan(cmd.angular_yaw) || std::isinf(cmd.angular_yaw))
    {
        rejection_reason = "Command contains NaN or Infinite values";
        return false;
    }

    // 3. Timestamp validation
    rclcpp::Time cmd_time(cmd.header.stamp);
    if (cmd_time.nanoseconds() == 0)
    {
        rejection_reason = "Command has invalid/zero timestamp";
        return false;
    }

    double age = (now - cmd_time).seconds();
    if (age < -1.0)
    {
        rejection_reason = "Command timestamp is in the future (" + std::to_string(age) + "s)";
        return false;
    }
    if (age > command_timeout_)
    {
        rejection_reason = "Command is stale (age: " + std::to_string(age) + "s, limit: " + std::to_string(command_timeout_) + "s)";
        return false;
    }

    return true;
}

void CommandValidator::clamp(messages::msg::VelocityCommand& cmd, double current_altitude) const
{
    // 1. Clamp linear velocity vector magnitude
    double vel_mag = std::sqrt(cmd.linear_x * cmd.linear_x + 
                               cmd.linear_y * cmd.linear_y + 
                               cmd.linear_z * cmd.linear_z);
    if (vel_mag > max_velocity_ && vel_mag > 1e-6)
    {
        double scale = max_velocity_ / vel_mag;
        cmd.linear_x *= scale;
        cmd.linear_y *= scale;
        cmd.linear_z *= scale;
    }

    // 2. Clamp yaw rate
    if (std::abs(cmd.angular_yaw) > max_yaw_rate_)
    {
        cmd.angular_yaw = std::copysign(max_yaw_rate_, cmd.angular_yaw);
    }

    // 3. Clamp altitude limits
    if (current_altitude <= minimum_altitude_ && cmd.linear_z < 0.0)
    {
        cmd.linear_z = 0.0f;
    }
    else if (current_altitude >= maximum_altitude_ && cmd.linear_z > 0.0)
    {
        cmd.linear_z = 0.0f;
    }
}

} // namespace px4_interface
