#include "operator_interface/health_manager.hpp"

HealthManager::HealthManager(rclcpp::Node * node)
: node_(node),
  sequence_number_(0)
{
    health_pub_ =
        node_->create_publisher<messages::msg::HealthStatus>(
            "/health/operator_interface",
            10);

    heartbeat_pub_ =
        node_->create_publisher<messages::msg::Heartbeat>(
            "/heartbeat/operator_interface",
            10);

    RCLCPP_INFO(
        node_->get_logger(),
        "HealthManager initialized");
}

void HealthManager::publish_health()
{
    messages::msg::HealthStatus msg;

    msg.node_name = "operator_interface";

    msg.alive = true;

    msg.fps = 0.0;

    msg.latency_ms = 0.0;

    msg.cpu_usage = 0.0;

    msg.memory_usage = 0.0;

    msg.error_count = 0;

    health_pub_->publish(msg);
}

void HealthManager::publish_heartbeat()
{
    messages::msg::Heartbeat msg;

    msg.node_name = "operator_interface";

    msg.sequence_number = sequence_number_++;

    heartbeat_pub_->publish(msg);
}