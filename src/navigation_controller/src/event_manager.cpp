#include "navigation_controller/event_manager.hpp"

namespace navigation_controller
{

EventManager::EventManager(rclcpp::Node* node)
: node_(node)
{
    event_publisher_ =
        node->create_publisher<messages::msg::SystemEvent>(
            "/system/events",
            10);
}

void EventManager::publishEvent(uint32_t event_type, uint32_t target_id, const std::string& description)
{
    messages::msg::SystemEvent msg;
    msg.header.stamp = node_->now();
    msg.interface_version = 1;
    msg.event_type = event_type;
    msg.target_id = target_id;
    msg.source_node = node_->get_name();
    msg.description = description;
    event_publisher_->publish(msg);
}

} // namespace navigation_controller
