#pragma once

#include <cstdint>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"

namespace target_database
{

struct TargetRecord
{
    uint32_t track_id{0U};
    uint32_t class_id{0U};
    std::vector<geometry_msgs::msg::Point> position_history;
    std::vector<geometry_msgs::msg::Vector3> velocity_history;
    std::vector<float> confidence_history;
    uint32_t track_age{0U};
    builtin_interfaces::msg::Time last_update;
};

}  // namespace target_database
