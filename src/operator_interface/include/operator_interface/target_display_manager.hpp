#ifndef OPERATOR_INTERFACE_TARGET_DISPLAY_MANAGER_HPP
#define OPERATOR_INTERFACE_TARGET_DISPLAY_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/target_history.hpp"

class TargetDisplayManager
{
public:
    explicit TargetDisplayManager(rclcpp::Node * node);

private:
    void target_history_callback(
        const messages::msg::TargetHistory::SharedPtr msg);

    rclcpp::Node * node_;

    rclcpp::Subscription<messages::msg::TargetHistory>::SharedPtr
        target_history_sub_;
};

#endif