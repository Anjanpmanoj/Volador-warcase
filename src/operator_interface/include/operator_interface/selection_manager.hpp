#ifndef OPERATOR_INTERFACE_SELECTION_MANAGER_HPP
#define OPERATOR_INTERFACE_SELECTION_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/selected_target.hpp"
#include "messages/srv/select_target.hpp"

class SelectionManager
{
public:
    explicit SelectionManager(rclcpp::Node * node);

    void select_target(uint32_t target_id);

private:
    rclcpp::Node * node_;

    rclcpp::Client<messages::srv::SelectTarget>::SharedPtr
        select_target_client_;

    uint32_t active_target_id_;

    bool has_selection_;
};

#endif