#pragma once

#include "messages/msg/velocity_command.hpp"

namespace navigation_controller
{

class CommandLimiter
{
public:

    CommandLimiter();

    void init(double max_velocity, double max_acceleration, double max_yaw_rate);

    messages::msg::VelocityCommand limit(
        const messages::msg::VelocityCommand& target_cmd,
        const messages::msg::VelocityCommand& prev_cmd,
        double dt);

private:

    double max_velocity_;

    double max_acceleration_;

    double max_yaw_rate_;
};

} // namespace navigation_controller
