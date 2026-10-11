#ifndef OPERATOR_INTERFACE_HEALTH_MANAGER_HPP
#define OPERATOR_INTERFACE_HEALTH_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/health_status.hpp"
#include "messages/msg/heartbeat.hpp"

class HealthManager
{
public:
    explicit HealthManager(rclcpp::Node * node);

    void publish_health();

    void publish_heartbeat();

private:
    rclcpp::Node * node_;

    rclcpp::Publisher<messages::msg::HealthStatus>::SharedPtr
        health_pub_;

    rclcpp::Publisher<messages::msg::Heartbeat>::SharedPtr
        heartbeat_pub_;

    uint64_t sequence_number_;
};

#endif