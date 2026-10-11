#include "mission_manager/health_manager.hpp"

HealthManager::HealthManager(
  rclcpp::Node::SharedPtr node)
: node_(node),
  sequence_number_(0)
{
  health_publisher_ =
    node_->create_publisher<
    messages::msg::HealthStatus>(
    "/health/mission_manager",
    10);

  heartbeat_publisher_ =
    node_->create_publisher<
    messages::msg::Heartbeat>(
    "/heartbeat/mission_manager",
    10);
}

void HealthManager::publishHealth()
{
  messages::msg::HealthStatus msg;

  msg.node_name = "mission_manager";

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

  msg.node_name = "mission_manager";

  msg.sequence_number =
    sequence_number_++;

  heartbeat_publisher_->publish(msg);
}
