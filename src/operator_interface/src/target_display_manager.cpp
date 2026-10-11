#include "operator_interface/target_display_manager.hpp"

TargetDisplayManager::TargetDisplayManager(rclcpp::Node * node)
: node_(node)
{
    target_history_sub_ =
        node_->create_subscription<messages::msg::TargetHistory>(
            "/targets/history",
            10,
            std::bind(
                &TargetDisplayManager::target_history_callback,
                this,
                std::placeholders::_1));

    RCLCPP_INFO(
        node_->get_logger(),
        "TargetDisplayManager initialized");
}

void TargetDisplayManager::target_history_callback(
    const messages::msg::TargetHistory::SharedPtr msg)
{
    RCLCPP_INFO(
        node_->get_logger(),
        "Received history for target %u",
        msg->target_id);
}