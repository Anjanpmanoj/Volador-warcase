#include "tracker/health_manager.hpp"

namespace tracker
{

HealthManager::HealthManager(rclcpp::Node* node)
: node_(node),
  sequence_number_(0)
{
    health_publisher_ =
        node->create_publisher<messages::msg::HealthStatus>(
            "/health/tracker",
            10);

    heartbeat_publisher_ =
        node->create_publisher<messages::msg::Heartbeat>(
            "/heartbeat/tracker",
            10);
}

void HealthManager::publishHealth()
{
    messages::msg::HealthStatus msg;
    msg.header.stamp = node_->now();
    msg.interface_version = 1;
    msg.node_name = "tracker";
    msg.alive = true;
    msg.fps = 0.0;
    msg.latency_ms = 0.0;
    msg.cpu_usage = 0.0;
    msg.memory_usage = 0.0;
    msg.error_count = 0;
    health_publisher_->publish(msg);
}

void HealthManager::publishHeartbeat()
{
    messages::msg::Heartbeat msg;
    msg.header.stamp = node_->now();
    msg.interface_version = 1;
    msg.node_name = "tracker";
    msg.sequence_number = sequence_number_++;
    heartbeat_publisher_->publish(msg);
}

} // namespace tracker
