#pragma once

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "messages/msg/system_event.hpp"

namespace px4_interface
{

class EventManager
{
public:

    explicit EventManager(rclcpp::Node* node);

    void publishEvent(uint32_t event_type, uint32_t target_id, const std::string& description);

private:

    rclcpp::Node* node_;

    rclcpp::Publisher<messages::msg::SystemEvent>::SharedPtr
        event_publisher_;
};

} // namespace px4_interface
