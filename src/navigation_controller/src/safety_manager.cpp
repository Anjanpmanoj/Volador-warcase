#include "navigation_controller/safety_manager.hpp"
#include <cmath>

namespace navigation_controller
{

SafetyManager::SafetyManager()
{
}

bool SafetyManager::validateCommand(
    const messages::msg::VelocityCommand& cmd,
    messages::msg::VelocityCommand& sanitized_cmd)
{
    sanitized_cmd = cmd;
    bool is_safe = true;

    if (std::isnan(cmd.linear_x) || std::isinf(cmd.linear_x)) { sanitized_cmd.linear_x = 0.0f; is_safe = false; }
    if (std::isnan(cmd.linear_y) || std::isinf(cmd.linear_y)) { sanitized_cmd.linear_y = 0.0f; is_safe = false; }
    if (std::isnan(cmd.linear_z) || std::isinf(cmd.linear_z)) { sanitized_cmd.linear_z = 0.0f; is_safe = false; }

    if (std::isnan(cmd.angular_roll) || std::isinf(cmd.angular_roll)) { sanitized_cmd.angular_roll = 0.0f; is_safe = false; }
    if (std::isnan(cmd.angular_pitch) || std::isinf(cmd.angular_pitch)) { sanitized_cmd.angular_pitch = 0.0f; is_safe = false; }
    if (std::isnan(cmd.angular_yaw) || std::isinf(cmd.angular_yaw)) { sanitized_cmd.angular_yaw = 0.0f; is_safe = false; }

    return is_safe;
}

} // namespace navigation_controller
