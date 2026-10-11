#pragma once

#include <deque>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "rclcpp/rclcpp.hpp"

namespace tracker
{

class VelocityEstimator
{
public:
    explicit VelocityEstimator(rclcpp::Node* node);

    void init(int velocity_window);

    geometry_msgs::msg::Vector3 estimateVelocity(const std::deque<geometry_msgs::msg::Point>& positions,
                                                 const std::deque<rclcpp::Time>& timestamps,
                                                 const geometry_msgs::msg::Vector3& fallback_velocity) const;

private:
    rclcpp::Node* node_;
    size_t velocity_window_{5U};
};

}  // namespace tracker
