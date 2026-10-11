#include "navigation_controller/log_manager.hpp"

namespace navigation_controller
{

LogManager::LogManager(rclcpp::Node* node)
: node_(node)
{
    log_publisher_ =
        node->create_publisher<messages::msg::SystemLog>(
            "/system/log",
            10);
}

void LogManager::log(uint32_t severity, const std::string& message)
{
    messages::msg::SystemLog msg;
    msg.header.stamp = node_->now();
    msg.interface_version = 1;
    msg.severity = severity;
    msg.node_name = node_->get_name();
    msg.message = message;
    log_publisher_->publish(msg);

    switch (severity) {
        case 0: // DEBUG
            RCLCPP_DEBUG(node_->get_logger(), "%s", message.c_str());
            break;
        case 1: // INFO
            RCLCPP_INFO(node_->get_logger(), "%s", message.c_str());
            break;
        case 2: // WARN
            RCLCPP_WARN(node_->get_logger(), "%s", message.c_str());
            break;
        case 3: // ERROR
            RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
            break;
        case 4: // FATAL
            RCLCPP_FATAL(node_->get_logger(), "%s", message.c_str());
            break;
        default:
            RCLCPP_INFO(node_->get_logger(), "%s", message.c_str());
            break;
    }
}

void LogManager::logInfo(const std::string& message)
{
    log(1, message);
}

void LogManager::logWarning(const std::string& message)
{
    log(2, message);
}

void LogManager::logError(const std::string& message)
{
    log(3, message);
}

} // namespace navigation_controller
