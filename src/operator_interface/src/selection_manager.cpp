#include "operator_interface/selection_manager.hpp"

SelectionManager::SelectionManager(rclcpp::Node * node)
: node_(node),
  active_target_id_(0),
  has_selection_(false)
{
    select_target_client_ =
        node_->create_client<messages::srv::SelectTarget>("/mission/select_target");

    RCLCPP_INFO(
        node_->get_logger(),
        "SelectionManager initialized");
}

void SelectionManager::select_target(uint32_t target_id)
{
    active_target_id_ = target_id;

    has_selection_ = true;

    RCLCPP_INFO(
        node_->get_logger(),
        "Selected target %u. Sending SelectTarget service call...",
        target_id);

    if (select_target_client_->wait_for_service(std::chrono::milliseconds(100)))
    {
        auto request = std::make_shared<messages::srv::SelectTarget::Request>();
        request->target_id = target_id;

        select_target_client_->async_send_request(
            request,
            [this, target_id](rclcpp::Client<messages::srv::SelectTarget>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (response->success) {
                        RCLCPP_INFO(node_->get_logger(), "SelectTarget service succeeded: %s", response->message.c_str());
                    } else {
                        RCLCPP_WARN(node_->get_logger(), "SelectTarget service rejected request: %s", response->message.c_str());
                    }
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(node_->get_logger(), "SelectTarget service call failed: %s", e.what());
                }
            });
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(), "SelectTarget service is not available.");
    }
}