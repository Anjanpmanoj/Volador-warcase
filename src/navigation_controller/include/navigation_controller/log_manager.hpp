#pragma once

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "messages/msg/system_log.hpp"

namespace navigation_controller
{

class LogManager
{
public:

    explicit LogManager(rclcpp::Node* node);

    void log(uint32_t severity, const std::string& message);
    void logInfo(const std::string& message);
    void logWarning(const std::string& message);
    void logError(const std::string& message);

private:

    rclcpp::Node* node_;

    rclcpp::Publisher<messages::msg::SystemLog>::SharedPtr
        log_publisher_;
};

} // namespace navigation_controller
