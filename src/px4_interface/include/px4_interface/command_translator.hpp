#pragma once

#include "messages/msg/velocity_command.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <string>

namespace px4_interface
{

class CommandTranslator
{
public:
    CommandTranslator() = default;

    geometry_msgs::msg::Twist translate(const messages::msg::VelocityCommand& cmd) const;

    std::string identifyCommandType(const messages::msg::VelocityCommand& cmd) const;
};

} // namespace px4_interface
