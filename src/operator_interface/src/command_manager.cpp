#include "operator_interface/command_manager.hpp"

CommandManager::CommandManager(rclcpp::Node * node)
: node_(node)
{
    cancel_search_client_ =
        node_->create_client<messages::srv::CancelSearch>("cancel_search");

    resume_patrol_client_ =
        node_->create_client<messages::srv::ResumePatrol>("resume_patrol");

    RCLCPP_INFO(
        node_->get_logger(),
        "CommandManager initialized");
}

void CommandManager::cancel_search()
{
    RCLCPP_INFO(
        node_->get_logger(),
        "Cancel search requested. Sending service call...");

    if (cancel_search_client_->wait_for_service(std::chrono::milliseconds(100)))
    {
        auto request = std::make_shared<messages::srv::CancelSearch::Request>();
        cancel_search_client_->async_send_request(
            request,
            [this](rclcpp::Client<messages::srv::CancelSearch>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (response->success) {
                        RCLCPP_INFO(node_->get_logger(), "CancelSearch service succeeded: %s", response->message.c_str());
                    } else {
                        RCLCPP_WARN(node_->get_logger(), "CancelSearch service failed: %s", response->message.c_str());
                    }
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(node_->get_logger(), "CancelSearch service call failed: %s", e.what());
                }
            });
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(), "CancelSearch service is not available.");
    }
}

void CommandManager::resume_patrol()
{
    RCLCPP_INFO(
        node_->get_logger(),
        "Resume patrol requested. Sending service call...");

    if (resume_patrol_client_->wait_for_service(std::chrono::milliseconds(100)))
    {
        auto request = std::make_shared<messages::srv::ResumePatrol::Request>();
        resume_patrol_client_->async_send_request(
            request,
            [this](rclcpp::Client<messages::srv::ResumePatrol>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (response->success) {
                        RCLCPP_INFO(node_->get_logger(), "ResumePatrol service succeeded: %s", response->message.c_str());
                    } else {
                        RCLCPP_WARN(node_->get_logger(), "ResumePatrol service failed: %s", response->message.c_str());
                    }
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(node_->get_logger(), "ResumePatrol service call failed: %s", e.what());
                }
            });
    }
    else
    {
        RCLCPP_WARN(node_->get_logger(), "ResumePatrol service is not available.");
    }
}