#ifndef MISSION_MANAGER_HEALTH_MANAGER_HPP_
#define MISSION_MANAGER_HEALTH_MANAGER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "messages/msg/health_status.hpp"
#include "messages/msg/heartbeat.hpp"

class HealthManager
{
public:
  explicit HealthManager(
    rclcpp::Node::SharedPtr node);

  void publishHealth();

  void publishHeartbeat();

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp::Publisher<
    messages::msg::HealthStatus>::SharedPtr
    health_publisher_;

  rclcpp::Publisher<
    messages::msg::Heartbeat>::SharedPtr
    heartbeat_publisher_;

  uint64_t sequence_number_;
};

#endif
