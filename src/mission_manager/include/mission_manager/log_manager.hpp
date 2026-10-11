#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"

class LogManager
{
public:
  explicit LogManager(rclcpp::Node * node);

  void logInfo(const std::string & message);
  void logWarning(const std::string & message);
  void logError(const std::string & message);

private:
  rclcpp::Node * node_;
};
