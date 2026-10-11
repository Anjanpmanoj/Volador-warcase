#ifndef OPERATOR_INTERFACE_COMMAND_MANAGER_HPP
#define OPERATOR_INTERFACE_COMMAND_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include "messages/srv/cancel_search.hpp"
#include "messages/srv/resume_patrol.hpp"

class CommandManager
{
public:
    explicit CommandManager(rclcpp::Node * node);

    void cancel_search();

    void resume_patrol();

private:
    rclcpp::Node * node_;

    rclcpp::Client<messages::srv::CancelSearch>::SharedPtr cancel_search_client_;
    rclcpp::Client<messages::srv::ResumePatrol>::SharedPtr resume_patrol_client_;
};

#endif