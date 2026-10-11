#include "px4_interface/command_translator.hpp"
#include <cmath>

namespace px4_interface
{

geometry_msgs::msg::Twist CommandTranslator::translate(const messages::msg::VelocityCommand& cmd) const
{
    geometry_msgs::msg::Twist twist;
    twist.linear.x = cmd.linear_x;
    twist.linear.y = cmd.linear_y;
    twist.linear.z = cmd.linear_z;
    twist.angular.x = 0.0;
    twist.angular.y = 0.0;
    twist.angular.z = cmd.angular_yaw;
    return twist;
}

std::string CommandTranslator::identifyCommandType(const messages::msg::VelocityCommand& cmd) const
{
    double linear_speed = std::sqrt(cmd.linear_x * cmd.linear_x + 
                                    cmd.linear_y * cmd.linear_y + 
                                    cmd.linear_z * cmd.linear_z);
    double yaw_speed = std::abs(cmd.angular_yaw);

    if (linear_speed < 1e-3 && yaw_speed < 1e-3)
    {
        return "Hover/Stop";
    }
    
    // We can check if it corresponds to specific navigation modes
    // Orbit: has non-zero yaw rate and lateral/forward velocity
    // Approach/Follow: has forward velocity and yaw rate aligned with target
    // We can output descriptive tags for these
    if (linear_speed >= 1e-3 && yaw_speed >= 1e-3)
    {
        // Orbit typically involves significant lateral velocity and yaw rate
        if (std::abs(cmd.linear_y) > 0.5 * linear_speed)
        {
            return "Orbit Command";
        }
        else
        {
            return "Approach/Follow Command";
        }
    }
    
    if (yaw_speed >= 1e-3)
    {
        return "Yaw Rate Command";
    }
    
    return "Linear Velocity Command";
}

} // namespace px4_interface
