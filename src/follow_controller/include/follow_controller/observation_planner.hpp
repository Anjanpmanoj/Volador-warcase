#ifndef FOLLOW_CONTROLLER__OBSERVATION_PLANNER_HPP_
#define FOLLOW_CONTROLLER__OBSERVATION_PLANNER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "messages/msg/observation_point.hpp"
#include "messages/msg/target_state.hpp"

namespace follow_controller
{

class ObservationPlanner
{
public:
    ObservationPlanner();
    ~ObservationPlanner() = default;

    void init(double desired_standoff,
              double desired_view_angle_deg,
              double side_offset_angle_deg,
              double min_horizontal_safety_margin,
              double min_radius = 5.0,
              double max_radius = 50.0);

    void setParameters(double desired_standoff,
                       double desired_view_angle_deg,
                       double side_offset_angle_deg,
                       double min_horizontal_safety_margin,
                       double min_radius = 5.0,
                       double max_radius = 50.0);

    void reset();

    messages::msg::ObservationPoint computeObservationPoint(
        const messages::msg::TargetState& target_state,
        const geometry_msgs::msg::Point& drone_position,
        double drone_yaw,
        const std::string& follow_mode,
        double orbit_speed,
        double dt,
        bool fast_bearing_tracking = false);

private:
    double desired_standoff_{15.0};
    double desired_view_angle_deg_{30.0};
    double side_offset_angle_deg_{45.0};
    double min_horizontal_safety_margin_{5.0};
    double min_radius_{5.0};
    double max_radius_{50.0};

    bool has_filtered_bearing_{false};
    double filtered_bearing_rad_{0.0};
    double last_req_standoff_{-1.0};
    double last_target_heading_{0.0};
    bool has_target_heading_{false};
};

}  // namespace follow_controller

#endif  // FOLLOW_CONTROLLER__OBSERVATION_PLANNER_HPP_
