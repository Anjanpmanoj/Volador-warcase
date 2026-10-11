#pragma once

#include <cmath>
#include <algorithm>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "follow_controller/target_state_estimator.hpp"
#include "messages/msg/observation_point.hpp"

namespace follow_controller
{

struct FollowSetpoint
{
    geometry_msgs::msg::Point position;
    geometry_msgs::msg::Vector3 velocity;
    geometry_msgs::msg::Point desired_obs_world;
    double bearing{0.0};
    bool valid{false};
};

/// Trajectory Generation Module.
///
/// Generates smooth, continuous trajectory setpoints (follow points) towards
/// desired observation positions using a 2nd-order critically damped system.
///
/// Key improvements over the original:
///   - Bearing is low-pass filtered: only updated by ≥2° changes and blended
///     with a slow EWMA, preventing sudden desired_obs jumps from small target
///     estimate perturbations.
///   - Standoff (horizontal distance) changes are rate-limited per cycle.
///   - Setpoint velocity is clamped to max_velocity_ to prevent instability.
class TrajectoryGenerator
{
public:
    TrajectoryGenerator();

    void init(double natural_frequency_wn = 3.0,
              double damping_ratio_zeta  = 1.0,
              double max_velocity        = 5.0);

    void setParameters(double natural_frequency_wn,
                       double damping_ratio_zeta,
                       double max_velocity);

    void reset();

    /// Update trajectory setpoint using 2nd-order critically damped dynamics.
    void update(
        const TargetStateEstimator& target_estimator,
        const geometry_msgs::msg::Point& drone_pos,
        double drone_yaw,
        double desired_standoff,
        double view_angle_deg,
        const std::string& follow_mode,
        double orbit_speed,
        double dt);

    /// Update trajectory setpoint directly from ObservationPoint.
    void updateWithObservationPoint(
        const messages::msg::ObservationPoint& obs_pt,
        const geometry_msgs::msg::Point& drone_pos,
        double dt);

    const FollowSetpoint& getSetpoint() const { return current_setpoint_; }

private:
    FollowSetpoint current_setpoint_;

    double wn_{3.0};          ///< Natural frequency [rad/s]
    double zeta_{1.0};        ///< Damping ratio (1.0 = critically damped)
    double max_velocity_{5.0};///< Max magnitude of setpoint velocity [m/s]

    double last_bearing_{0.0};
    bool   has_bearing_{false};

    double last_req_standoff_{-1.0}; ///< Previous standoff for rate-limiting

    /// Maximum bearing change applied per update cycle [rad].
    /// Limits how fast the desired observation point can orbit the target.
    static constexpr double kBearingEwmaAlpha   = 0.25;  ///< EWMA weight for bearing updates
    static constexpr double kBearingMinChangeDeg = 2.0;  ///< Min angular change to trigger update [deg]
    static constexpr double kStandoffMaxChangePerSec = 2.0; ///< Max standoff rate of change [m/s]
};

} // namespace follow_controller
