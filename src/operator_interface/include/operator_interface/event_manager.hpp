#ifndef OPERATOR_INTERFACE_EVENT_MANAGER_HPP
#define OPERATOR_INTERFACE_EVENT_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/system_event.hpp"

class EventManager
{
public:
    explicit EventManager(rclcpp::Node * node);

    void publish_event(const std::string & event_name);

private:
    rclcpp::Node * node_;

    rclcpp::Publisher<messages::msg::SystemEvent>::SharedPtr
        event_pub_;
};

#endif