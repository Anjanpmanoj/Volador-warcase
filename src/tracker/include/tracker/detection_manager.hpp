#pragma once

#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "messages/msg/detection_array.hpp"
#include "messages/msg/detection.hpp"

namespace tracker
{

class DetectionManager
{
public:

    explicit DetectionManager(rclcpp::Node* node);

    std::vector<messages::msg::Detection> processDetections(
        const messages::msg::DetectionArray::ConstSharedPtr& msg);

private:

    rclcpp::Node* node_;
};

} // namespace tracker
