#include "follow_controller/observation_planner.hpp"
#include <cmath>
#include <algorithm>

namespace follow_controller
{

ObservationPlanner::ObservationPlanner()
{
    reset();
}

void ObservationPlanner::init(double desired_standoff,
                              double desired_view_angle_deg,
                              double side_offset_angle_deg,
                              double min_horizontal_safety_margin,
                              double min_radius,
                              double max_radius)
{
    desired_standoff_              = std::max(2.0, desired_standoff);
    desired_view_angle_deg_        = std::max(0.0, std::min(85.0, desired_view_angle_deg));
    side_offset_angle_deg_         = side_offset_angle_deg;
    min_horizontal_safety_margin_  = std::max(1.0, min_horizontal_safety_margin);
    min_radius_                    = std::max(1.0, min_radius);
    max_radius_                    = std::max(min_radius_, max_radius);
    reset();
}

void ObservationPlanner::setParameters(double desired_standoff,
                                       double desired_view_angle_deg,
                                       double side_offset_angle_deg,
                                       double min_horizontal_safety_margin,
                                       double min_radius,
                                       double max_radius)
{
    desired_standoff_              = std::max(2.0, desired_standoff);
    desired_view_angle_deg_        = std::max(0.0, std::min(85.0, desired_view_angle_deg));
    side_offset_angle_deg_         = side_offset_angle_deg;
    min_horizontal_safety_margin_  = std::max(1.0, min_horizontal_safety_margin);
    min_radius_                    = std::max(1.0, min_radius);
    max_radius_                    = std::max(min_radius_, max_radius);
}

void ObservationPlanner::reset()
{
    has_filtered_bearing_ = false;
    filtered_bearing_rad_ = 0.0;
    last_req_standoff_   = -1.0;
    last_target_heading_ = 0.0;
    has_target_heading_ = false;
}

messages::msg::ObservationPoint ObservationPlanner::computeObservationPoint(
    const messages::msg::TargetState& target_state,
    const geometry_msgs::msg::Point& drone_position,
    double drone_yaw,
    const std::string& follow_mode,
    double orbit_speed,
    double dt,
    bool fast_bearing_tracking)
{
    messages::msg::ObservationPoint obs_msg;
    obs_msg.interface_version = 1U;
    obs_msg.target_id = target_state.target_id;
    obs_msg.target_position = target_state.position;
    obs_msg.target_velocity = target_state.velocity;
    obs_msg.desired_standoff_distance = static_cast<float>(desired_standoff_);
    obs_msg.desired_view_angle_deg = static_cast<float>(desired_view_angle_deg_);
    obs_msg.side_offset_angle_deg = static_cast<float>(side_offset_angle_deg_);

    // 1. Maintain desired horizontal standoff distance
    double raw_standoff = desired_standoff_;
    raw_standoff = std::max(min_radius_, std::min(max_radius_, raw_standoff));

    // Smooth standoff transition
    if (last_req_standoff_ < 0.0) {
        last_req_standoff_ = raw_standoff;
    } else if (dt > 0.0) {
        constexpr double kMaxStandoffRate = 2.0; // m/s max change
        double max_delta = kMaxStandoffRate * dt;
        double delta = std::max(-max_delta, std::min(max_delta, raw_standoff - last_req_standoff_));
        last_req_standoff_ += delta;
    }
    const double standoff = last_req_standoff_;

    // 2. Compute drone's current bearing relative to the target
    const double dx = drone_position.x - target_state.position.x;
    const double dy = drone_position.y - target_state.position.y;
    const double horizontal_dist = std::sqrt(dx * dx + dy * dy);
    obs_msg.horizontal_distance_to_target = static_cast<float>(horizontal_dist);

    double current_drone_bearing = 0.0;
    if (horizontal_dist > 0.01) {
        current_drone_bearing = std::atan2(dy, dx);
    } else {
        current_drone_bearing = drone_yaw + M_PI;
    }
    while (current_drone_bearing >  M_PI) current_drone_bearing -= 2.0 * M_PI;
    while (current_drone_bearing < -M_PI) current_drone_bearing += 2.0 * M_PI;

    // Initialize filtered bearing to current drone bearing if not set
    if (!has_filtered_bearing_) {
        filtered_bearing_rad_ = current_drone_bearing;
        has_filtered_bearing_ = true;
    }

    // 3. Determine the desired bearing
    // Orbiting logic is completely removed: do not rotate bearing continuously.
    double desired_bearing = filtered_bearing_rad_;
    {
        // Follow / normal mode: target-heading-relative or current approach bearing
        double target_vx = target_state.velocity.x;
        double target_vy = target_state.velocity.y;
        double target_speed = std::sqrt(target_vx * target_vx + target_vy * target_vy);
        double target_heading = current_drone_bearing;
        if (target_speed > 0.3) {
            target_heading = std::atan2(target_vy, target_vx);
            last_target_heading_ = target_heading;
            has_target_heading_ = true;
        } else if (has_target_heading_) {
            target_heading = last_target_heading_;
        } else {
            // Stationary target without prior heading: align with approach bearing
            target_heading = current_drone_bearing;
        }

        double side_offset_rad = side_offset_angle_deg_ * M_PI / 180.0;
        desired_bearing = target_heading + side_offset_rad;
        while (desired_bearing >  M_PI) desired_bearing -= 2.0 * M_PI;
        while (desired_bearing < -M_PI) desired_bearing += 2.0 * M_PI;

        // Reposition along a smooth circular arc around the target to desired_bearing
        if (dt > 0.0) {
            double bearing_diff = desired_bearing - filtered_bearing_rad_;
            while (bearing_diff >  M_PI) bearing_diff -= 2.0 * M_PI;
            while (bearing_diff < -M_PI) bearing_diff += 2.0 * M_PI;

            if (fast_bearing_tracking) {
                filtered_bearing_rad_ = desired_bearing;
            } else {
                // Angular step size matching the orbit speed
                double max_angular_rate = orbit_speed / std::max(standoff, 1.0);
                double max_angle_step = max_angular_rate * dt;

                if (std::abs(bearing_diff) > max_angle_step) {
                    filtered_bearing_rad_ += std::copysign(max_angle_step, bearing_diff);
                } else {
                    filtered_bearing_rad_ = desired_bearing;
                }
            }

            while (filtered_bearing_rad_ >  M_PI) filtered_bearing_rad_ -= 2.0 * M_PI;
            while (filtered_bearing_rad_ < -M_PI) filtered_bearing_rad_ += 2.0 * M_PI;
        }
    }

    obs_msg.desired_bearing_rad = static_cast<float>(filtered_bearing_rad_);

    // 4. Overflight prevention check
    obs_msg.overflight_prevented = (horizontal_dist < min_horizontal_safety_margin_);

    // 5. Calculate desired 3D observation position
    // Horizontal observation position at standoff distance along filtered bearing
    obs_msg.desired_observation_position.x =
        target_state.position.x + standoff * std::cos(filtered_bearing_rad_);

    obs_msg.desired_observation_position.y =
        target_state.position.y + standoff * std::sin(filtered_bearing_rad_);

    // Explicit observation altitude definition (ISSUE 1 & 4):
    // Source of truth for altitude is the observation geometry:
    // When desired_view_angle_deg_ > 0, desired_altitude = target_z + standoff * tan(view_angle)
    // When view angle is 0, maintain current drone altitude.
    if (desired_view_angle_deg_ > 0.0) {
        double desired_alt_above_target = standoff * std::tan(desired_view_angle_deg_ * M_PI / 180.0);
        obs_msg.desired_observation_position.z = target_state.position.z + desired_alt_above_target;
    } else {
        obs_msg.desired_observation_position.z = drone_position.z;
    }

    return obs_msg;
}

}  // namespace follow_controller
