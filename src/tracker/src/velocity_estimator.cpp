#include "tracker/velocity_estimator.hpp"

#include <algorithm>

namespace tracker
{

VelocityEstimator::VelocityEstimator(rclcpp::Node* node)
: node_(node)
{
}

void VelocityEstimator::init(int velocity_window)
{
    velocity_window_ = velocity_window > 1 ? static_cast<size_t>(velocity_window) : 2U;
}

geometry_msgs::msg::Vector3 VelocityEstimator::estimateVelocity(
    const std::deque<geometry_msgs::msg::Point>& positions,
    const std::deque<rclcpp::Time>& timestamps,
    const geometry_msgs::msg::Vector3& fallback_velocity) const
{
    geometry_msgs::msg::Vector3 velocity = fallback_velocity;
    if (positions.size() < 2U || timestamps.size() < 2U) {
        return velocity;
    }

    const size_t sample_count = std::min({positions.size(), timestamps.size(), velocity_window_});
    const size_t first_index = positions.size() - sample_count;
    const double dt = (timestamps.back() - timestamps[first_index]).seconds();
    if (dt <= 1.0e-6) {
        return velocity;
    }

    velocity.x = (positions.back().x - positions[first_index].x) / dt;
    velocity.y = (positions.back().y - positions[first_index].y) / dt;
    velocity.z = (positions.back().z - positions[first_index].z) / dt;
    return velocity;
}

}  // namespace tracker
