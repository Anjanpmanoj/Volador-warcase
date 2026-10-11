#pragma once

#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "tf2_ros/buffer.h"

namespace tracker
{


struct BoundingBox
{
    float x{0.0F};      // Normalized center x
    float y{0.0F};      // Normalized center y
    float width{0.0F};  // Normalized width
    float height{0.0F}; // Normalized height
};

struct TargetDetection
{
    uint32_t class_id{0U};
    std::string class_name;
    BoundingBox bbox;
    float confidence{0.0F};
    bool has_position{false};
    geometry_msgs::msg::Point position_3d;
    std::string frame_id;
    std::string sensor_source;
};

struct CameraFrame
{
    sensor_msgs::msg::Image::ConstSharedPtr image;
    std::vector<TargetDetection> detections;
    rclcpp::Time timestamp;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
};

struct TargetState
{
    bool valid{false};
    int track_id{-1};
    BoundingBox bbox;
    float confidence{0.0F};
    rclcpp::Time timestamp;

    geometry_msgs::msg::Point position;
    geometry_msgs::msg::Vector3 velocity;
    uint8_t track_state{0U}; // 0=TENTATIVE, 1=CONFIRMED, 2=COASTING, 3=LOST
    std::string track_state_name;
};

class ITracker
{
public:
    virtual ~ITracker() = default;

    virtual bool initialize(const TargetDetection& detection,
                            const sensor_msgs::msg::Image::ConstSharedPtr& image) = 0;

    virtual bool update(const CameraFrame& frame) = 0;

    virtual void reset() = 0;

    virtual bool isTracking() const = 0;

    virtual float confidence() const = 0;

    virtual TargetState getTargetState() const = 0;
};

} // namespace tracker
