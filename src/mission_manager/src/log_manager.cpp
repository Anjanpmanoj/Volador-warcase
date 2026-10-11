#include "mission_manager/log_manager.hpp"

LogManager::LogManager(rclcpp::Node * node)
: node_(node)
{
}

void LogManager::logInfo(const std::string & message)
{
  RCLCPP_INFO(node_->get_logger(), "%s", message.c_str());
}

void LogManager::logWarning(const std::string & message)
{
  RCLCPP_WARN(node_->get_logger(), "%s", message.c_str());
}

void LogManager::logError(const std::string & message)
{
  RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
}
