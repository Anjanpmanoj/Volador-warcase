#include "operator_interface/log_manager.hpp"

LogManager::LogManager(rclcpp::Node * node)
: node_(node)
{
    log_pub_ =
        node_->create_publisher<messages::msg::SystemLog>(
            "/system/log",
            10);

    RCLCPP_INFO(
        node_->get_logger(),
        "LogManager initialized");
}

void LogManager::publish_log(
    const std::string & text)
{
    messages::msg::SystemLog msg;

    msg.severity = 0;

    msg.node_name = "operator_interface";

    msg.message = text;

    log_pub_->publish(msg);

    RCLCPP_INFO(
        node_->get_logger(),
        "Published log: %s",
        text.c_str());
}