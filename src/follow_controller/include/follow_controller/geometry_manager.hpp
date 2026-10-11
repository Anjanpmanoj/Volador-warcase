#pragma once

#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/header.hpp"

namespace follow_controller
{

class GeometryManager
{
public:

    explicit GeometryManager(rclcpp::Node* node);

    bool transformPointToBody(
        const geometry_msgs::msg::Point& world_point,
        geometry_msgs::msg::Point& body_point);

    bool getDronePose(
        geometry_msgs::msg::Point& position,
        double& yaw);

    bool projectWorldPointToImage(
        const geometry_msgs::msg::Point& world_point,
        double& pixel_x,
        double& pixel_y,
        const std_msgs::msg::Header& header);

private:

    rclcpp::Node* node_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

} // namespace follow_controller
