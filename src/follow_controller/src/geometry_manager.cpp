#include "follow_controller/geometry_manager.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace follow_controller
{

GeometryManager::GeometryManager(rclcpp::Node* node)
: node_(node)
{
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

bool GeometryManager::transformPointToBody(
    const geometry_msgs::msg::Point& world_point,
    geometry_msgs::msg::Point& body_point)
{
    geometry_msgs::msg::PointStamped stamped_world;
    // Use rclcpp::Time(0) to get latest available transform to avoid synchronization errors
    stamped_world.header.stamp = rclcpp::Time(0);
    stamped_world.header.frame_id = "world";
    stamped_world.point = world_point;

    geometry_msgs::msg::PointStamped stamped_body;
    try
    {
        if (tf_buffer_->canTransform("base_link", "world", tf2::TimePointZero, tf2::durationFromSec(0.05)))
        {
            stamped_body = tf_buffer_->transform(stamped_world, "base_link");
            body_point = stamped_body.point;
            return true;
        }
    }
    catch (const tf2::TransformException& ex)
    {
        // Don't spam warnings since TF might take a moment to initialize at startup
        RCLCPP_DEBUG(node_->get_logger(), "Failed to transform point: %s", ex.what());
    }

    return false;
}

bool GeometryManager::getDronePose(
    geometry_msgs::msg::Point& position,
    double& yaw)
{
    try
    {
        if (tf_buffer_->canTransform("world", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.05)))
        {
            auto t = tf_buffer_->lookupTransform("world", "base_link", tf2::TimePointZero);
            position.x = t.transform.translation.x;
            position.y = t.transform.translation.y;
            position.z = t.transform.translation.z;

            auto q = t.transform.rotation;
            yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            return true;
        }
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_DEBUG(node_->get_logger(), "Failed to get drone pose: %s", ex.what());
    }

    return false;
}

bool GeometryManager::projectWorldPointToImage(
    const geometry_msgs::msg::Point& world_point,
    double& pixel_x,
    double& pixel_y,
    const std_msgs::msg::Header& header)
{
    geometry_msgs::msg::PointStamped stamped_world;
    stamped_world.header = header;
    stamped_world.header.frame_id = "world";
    stamped_world.point = world_point;

    try
    {
        auto stamped_camera = tf_buffer_->transform(
            stamped_world,
            "camera_color_optical_frame",
            tf2::durationFromSec(0.05));

        if (stamped_camera.point.z <= 0.1)
        {
            return false;
        }

        double fx = node_->get_parameter("camera.fx").as_double();
        double fy = node_->get_parameter("camera.fy").as_double();
        double cx = node_->get_parameter("camera.cx").as_double();
        double cy = node_->get_parameter("camera.cy").as_double();

        pixel_x = fx * (stamped_camera.point.x / stamped_camera.point.z) + cx;
        pixel_y = fy * (stamped_camera.point.y / stamped_camera.point.z) + cy;
        return true;
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_DEBUG(node_->get_logger(), "Failed to project world point to image: %s", ex.what());
    }

    return false;
}

} // namespace follow_controller
