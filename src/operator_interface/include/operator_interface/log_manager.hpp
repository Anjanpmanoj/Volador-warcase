#ifndef OPERATOR_INTERFACE_LOG_MANAGER_HPP
#define OPERATOR_INTERFACE_LOG_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/system_log.hpp"

class LogManager
{
public:
    explicit LogManager(rclcpp::Node * node);

    void publish_log(const std::string & text);

private:
    rclcpp::Node * node_;

    rclcpp::Publisher<messages::msg::SystemLog>::SharedPtr
        log_pub_;
};

#endif