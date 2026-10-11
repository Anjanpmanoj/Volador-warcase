#pragma once

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/health_status.hpp"
#include "messages/msg/heartbeat.hpp"

namespace navigation_controller
{

class HealthManager
{
public:

    explicit HealthManager(rclcpp::Node* node);

    void publishHealth();

    void publishHeartbeat();

private:

    rclcpp::Node* node_;

    rclcpp::Publisher<messages::msg::HealthStatus>::SharedPtr
        health_publisher_;

    rclcpp::Publisher<messages::msg::Heartbeat>::SharedPtr
        heartbeat_publisher_;

    uint64_t sequence_number_;
};

} // namespace navigation_controller
