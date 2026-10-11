#pragma once

#include <memory>
#include <mutex>

#include "messages/msg/detection_array.hpp"
#include "messages/msg/tracked_target_array.hpp"
#include "messages/msg/target_state_array.hpp"
#include "messages/msg/selected_target.hpp"
#include "messages/msg/tracker_diagnostics.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tracker/detection_manager.hpp"
#include "tracker/event_manager.hpp"
#include "tracker/log_manager.hpp"
#include "tracker/track_manager.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

namespace tracker
{

class TrackerNode : public rclcpp::Node
{
public:
    TrackerNode();
    ~TrackerNode();

private:
    std::unique_ptr<DetectionManager> detection_manager_;
    std::unique_ptr<TrackManager> track_manager_;
    std::unique_ptr<EventManager> event_manager_;
    std::unique_ptr<LogManager> log_manager_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<messages::msg::DetectionArray>::SharedPtr detections_sub_;
    rclcpp::Publisher<messages::msg::TrackedTargetArray>::SharedPtr tracked_targets_pub_;
    rclcpp::Publisher<messages::msg::TargetStateArray>::SharedPtr target_state_pub_;
    rclcpp::Publisher<messages::msg::TargetState>::SharedPtr target_state_single_pub_;
    rclcpp::Publisher<messages::msg::TrackerDiagnostics>::SharedPtr diagnostics_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<messages::msg::SelectedTarget>::SharedPtr selected_target_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_pub_;

    std::string tracker_type_;
    double max_track_age_{};
    double operator_loss_timeout_{};
    int min_confirmed_frames_{};
    double association_threshold_{};
    int velocity_window_{};
    std::mutex tracker_mutex_;

    uint32_t selected_target_id_{0U};
    std::string image_topic_;
    sensor_msgs::msg::Image::ConstSharedPtr latest_image_;

    // Camera motion compensation state
    geometry_msgs::msg::TransformStamped prev_transform_cam_to_world_;
    rclcpp::Time prev_transform_stamp_{0, 0, RCL_ROS_TIME};
    geometry_msgs::msg::Vector3 camera_linear_velocity_{};
    geometry_msgs::msg::Vector3 camera_angular_velocity_{};
    bool has_prev_transform_{false};

    void updateCameraMotionEstimate(
        const geometry_msgs::msg::TransformStamped& current_transform,
        const rclcpp::Time& current_stamp);

    bool projectTrackToImage(
        const Track& track,
        const geometry_msgs::msg::TransformStamped& transform_world_to_camera,
        int image_width,
        int image_height,
        float& bbox_center_x,
        float& bbox_center_y,
        float& bbox_width,
        float& bbox_height) const;

    void detectionsCallback(const messages::msg::DetectionArray::ConstSharedPtr msg);
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
};

}  // namespace tracker
