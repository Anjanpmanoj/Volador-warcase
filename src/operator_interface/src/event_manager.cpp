#include "operator_interface/event_manager.hpp"

EventManager::EventManager(rclcpp::Node * node)
: node_(node)
{
    event_pub_ =
        node_->create_publisher<messages::msg::SystemEvent>(
            "/system/events",
            10);

    RCLCPP_INFO(
        node_->get_logger(),
        "EventManager initialized");
}

void EventManager::publish_event(
    const std::string & event_name)
{
    messages::msg::SystemEvent msg;

    msg.event_type = 0;

    msg.target_id = 0;

    msg.source_node = "operator_interface";

    msg.description = event_name;

    event_pub_->publish(msg);

    RCLCPP_INFO(
        node_->get_logger(),
        "Published event: %s",
        event_name.c_str());
}