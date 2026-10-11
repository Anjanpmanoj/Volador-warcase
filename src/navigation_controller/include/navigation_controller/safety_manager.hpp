#pragma once

#include "messages/msg/velocity_command.hpp"

namespace navigation_controller
{

class SafetyManager
{
public:

    SafetyManager();

    bool validateCommand(
        const messages::msg::VelocityCommand& cmd,
        messages::msg::VelocityCommand& sanitized_cmd);
};

} // namespace navigation_controller
