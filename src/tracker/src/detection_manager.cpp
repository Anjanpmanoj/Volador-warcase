#include "tracker/detection_manager.hpp"

namespace tracker
{

DetectionManager::DetectionManager(rclcpp::Node* node)
: node_(node)
{
}

std::vector<messages::msg::Detection> DetectionManager::processDetections(
    const messages::msg::DetectionArray::ConstSharedPtr& msg)
{
    std::vector<messages::msg::Detection> processed;
    if (!msg) {
        return processed;
    }

    processed.reserve(msg->detections.size());
    for (const auto& detection : msg->detections) {
        if (detection.bbox_width <= 0.0F || detection.bbox_height <= 0.0F) {
            continue;
        }
        processed.push_back(detection);
    }
    return processed;
}

}  // namespace tracker
