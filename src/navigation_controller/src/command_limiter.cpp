#include "navigation_controller/command_limiter.hpp"
#include <cmath>
#include <algorithm>

namespace navigation_controller
{

CommandLimiter::CommandLimiter()
: max_velocity_(5.0), max_acceleration_(2.0), max_yaw_rate_(1.0)
{
}

void CommandLimiter::init(double max_velocity, double max_acceleration, double max_yaw_rate)
{
    max_velocity_ = max_velocity;
    max_acceleration_ = max_acceleration;
    max_yaw_rate_ = max_yaw_rate;
}

messages::msg::VelocityCommand CommandLimiter::limit(
    const messages::msg::VelocityCommand& target_cmd,
    const messages::msg::VelocityCommand& prev_cmd,
    double dt)
{
    messages::msg::VelocityCommand limited_cmd = target_cmd;

    // 1. Velocity magnitude limit
    double speed = std::sqrt(target_cmd.linear_x * target_cmd.linear_x +
                             target_cmd.linear_y * target_cmd.linear_y +
                             target_cmd.linear_z * target_cmd.linear_z);
    if (speed > max_velocity_)
    {
        limited_cmd.linear_x = target_cmd.linear_x * (max_velocity_ / speed);
        limited_cmd.linear_y = target_cmd.linear_y * (max_velocity_ / speed);
        limited_cmd.linear_z = target_cmd.linear_z * (max_velocity_ / speed);
    }

    // 2. Acceleration limit
    if (dt > 0.0)
    {
        double d_vx = limited_cmd.linear_x - prev_cmd.linear_x;
        double d_vy = limited_cmd.linear_y - prev_cmd.linear_y;
        double d_vz = limited_cmd.linear_z - prev_cmd.linear_z;

        double dv_mag = std::sqrt(d_vx * d_vx + d_vy * d_vy + d_vz * d_vz);
        double max_dv = max_acceleration_ * dt;

        if (dv_mag > max_dv)
        {
            limited_cmd.linear_x = prev_cmd.linear_x + d_vx * (max_dv / dv_mag);
            limited_cmd.linear_y = prev_cmd.linear_y + d_vy * (max_dv / dv_mag);
            limited_cmd.linear_z = prev_cmd.linear_z + d_vz * (max_dv / dv_mag);
        }
    }

    // 3. Yaw rate limit
    limited_cmd.angular_yaw = std::clamp(target_cmd.angular_yaw, (float)-max_yaw_rate_, (float)max_yaw_rate_);

    // Keep roll/pitch zeroed
    limited_cmd.angular_roll = 0.0f;
    limited_cmd.angular_pitch = 0.0f;

    return limited_cmd;
}

} // namespace navigation_controller
