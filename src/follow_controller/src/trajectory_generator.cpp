#include "follow_controller/trajectory_generator.hpp"

namespace follow_controller
{

TrajectoryGenerator::TrajectoryGenerator()
{
    reset();
}

void TrajectoryGenerator::init(double natural_frequency_wn,
                               double damping_ratio_zeta,
                               double max_velocity)
{
    wn_           = natural_frequency_wn;
    zeta_         = damping_ratio_zeta;
    max_velocity_ = max_velocity;
    reset();
}

void TrajectoryGenerator::setParameters(double natural_frequency_wn,
                                        double damping_ratio_zeta,
                                        double max_velocity)
{
    wn_           = natural_frequency_wn;
    zeta_         = damping_ratio_zeta;
    max_velocity_ = max_velocity;
}

void TrajectoryGenerator::reset()
{
    current_setpoint_.valid = false;
    current_setpoint_.position.x = 0.0;
    current_setpoint_.position.y = 0.0;
    current_setpoint_.position.z = 0.0;
    current_setpoint_.velocity.x = 0.0;
    current_setpoint_.velocity.y = 0.0;
    current_setpoint_.velocity.z = 0.0;
    current_setpoint_.desired_obs_world.x = 0.0;
    current_setpoint_.desired_obs_world.y = 0.0;
    current_setpoint_.desired_obs_world.z = 0.0;
    current_setpoint_.bearing = 0.0;
    has_bearing_       = false;
    last_bearing_      = 0.0;
    last_req_standoff_ = -1.0;
}

void TrajectoryGenerator::update(
    const TargetStateEstimator& target_estimator,
    const geometry_msgs::msg::Point& drone_pos,
    double drone_yaw,
    double desired_standoff,
    double view_angle_deg,
    const std::string& follow_mode,
    double orbit_speed,
    double dt)
{
    (void)desired_standoff;   // Standoff derived geometrically from altitude + view_angle
    if (!target_estimator.isValid() || dt <= 0.0)
    {
        return;
    }

    const auto& target_pos = target_estimator.getFilteredPosition();
    const auto& target_vel = target_estimator.getFilteredVelocity();

    // -------------------------------------------------------------------------
    // 1. Compute required standoff from current altitude and view angle.
    //    Rate-limit standoff changes so altitude perturbations don't instantly
    //    teleport the desired observation point.
    // -------------------------------------------------------------------------
    const double current_alt_above_target = std::max(drone_pos.z - target_pos.z, 0.5);
    const double view_rad = view_angle_deg * M_PI / 180.0;
    const double raw_req_standoff = current_alt_above_target / std::tan(view_rad);

    double req_standoff;
    if (last_req_standoff_ < 0.0)
    {
        // First cycle — seed directly
        req_standoff = raw_req_standoff;
    }
    else
    {
        // Rate-limit: max change per second = kStandoffMaxChangePerSec
        const double max_delta = kStandoffMaxChangePerSec * dt;
        const double delta = std::max(-max_delta,
                             std::min(max_delta, raw_req_standoff - last_req_standoff_));
        req_standoff = last_req_standoff_ + delta;
    }
    last_req_standoff_ = req_standoff;

    // -------------------------------------------------------------------------
    // 2. Bearing update — low-pass filtered.
    //
    //    Problem with raw atan2 every cycle: any small perturbation in the
    //    filtered target position causes the bearing to spin, instantly moving
    //    desired_obs to a completely different side of the target.
    //
    //    Fix: only update the bearing when the new atan2 value differs from
    //    last_bearing_ by at least kBearingMinChangeDeg, and even then blend
    //    with EWMA (alpha = kBearingEwmaAlpha).
    // -------------------------------------------------------------------------
    const double obs_dx   = drone_pos.x - target_pos.x;
    const double obs_dy   = drone_pos.y - target_pos.y;
    const double obs_dist = std::sqrt(obs_dx * obs_dx + obs_dy * obs_dy);

    if (obs_dist > 0.5)
    {
        const double raw_bearing = std::atan2(obs_dy, obs_dx);

        if (!has_bearing_)
        {
            // First valid bearing — seed directly
            last_bearing_ = raw_bearing;
            has_bearing_  = true;
        }
        else
        {
            // Angular difference (wrapped to [-π, π])
            double delta_bearing = raw_bearing - last_bearing_;
            while (delta_bearing >  M_PI) delta_bearing -= 2.0 * M_PI;
            while (delta_bearing < -M_PI) delta_bearing += 2.0 * M_PI;

            const double min_change_rad = kBearingMinChangeDeg * M_PI / 180.0;
            if (std::abs(delta_bearing) >= min_change_rad)
            {
                // Blend new bearing using EWMA (not hard assignment)
                last_bearing_ += kBearingEwmaAlpha * delta_bearing;
                while (last_bearing_ >  M_PI) last_bearing_ -= 2.0 * M_PI;
                while (last_bearing_ < -M_PI) last_bearing_ += 2.0 * M_PI;
            }
            // else: ignore sub-threshold bearing change — observation point stays put
        }
    }
    else if (!has_bearing_)
    {
        // Fallback: drone is very close to target — use opposite of drone heading
        last_bearing_ = drone_yaw + M_PI;
        while (last_bearing_ >  M_PI) last_bearing_ -= 2.0 * M_PI;
        while (last_bearing_ < -M_PI) last_bearing_ += 2.0 * M_PI;
        has_bearing_ = true;
    }

    // -------------------------------------------------------------------------
    // 3. Desired observation point in world frame.
    // -------------------------------------------------------------------------
    geometry_msgs::msg::Point desired_obs;
    desired_obs.x = target_pos.x + req_standoff * std::cos(last_bearing_);
    desired_obs.y = target_pos.y + req_standoff * std::sin(last_bearing_);
    desired_obs.z = target_pos.z + current_alt_above_target;

    current_setpoint_.desired_obs_world = desired_obs;
    current_setpoint_.bearing           = last_bearing_;

    if (!current_setpoint_.valid)
    {
        // First update: seed setpoint at drone position for a smooth start.
        current_setpoint_.position = drone_pos;
        current_setpoint_.velocity = target_vel;
        current_setpoint_.valid    = true;
        return;
    }

    // -------------------------------------------------------------------------
    // 4. 2nd-order critically-damped system for setpoint evolution.
    //
    //    a_sp = wn² · (desired_obs - pos_sp) − 2ζwn · (vel_sp − target_vel)
    //
    //    With wn=3.0, zeta=1.0 the settling time ≈ 4/(ζ·wn) = 1.33 s.
    // -------------------------------------------------------------------------
    const double err_x = desired_obs.x - current_setpoint_.position.x;
    const double err_y = desired_obs.y - current_setpoint_.position.y;
    const double err_z = desired_obs.z - current_setpoint_.position.z;

    const double rel_vel_x = current_setpoint_.velocity.x - target_vel.x;
    const double rel_vel_y = current_setpoint_.velocity.y - target_vel.y;
    const double rel_vel_z = current_setpoint_.velocity.z - target_vel.z;

    const double wn2     = wn_ * wn_;
    const double damping = 2.0 * zeta_ * wn_;

    const double accel_x = wn2 * err_x - damping * rel_vel_x;
    const double accel_y = wn2 * err_y - damping * rel_vel_y;
    const double accel_z = wn2 * err_z - damping * rel_vel_z;

    // Integrate velocity
    current_setpoint_.velocity.x += accel_x * dt;
    current_setpoint_.velocity.y += accel_y * dt;
    current_setpoint_.velocity.z += accel_z * dt;

    // Clamp setpoint velocity to max_velocity_ to prevent runaway during large errors
    const double sp_speed = std::sqrt(
        current_setpoint_.velocity.x * current_setpoint_.velocity.x +
        current_setpoint_.velocity.y * current_setpoint_.velocity.y +
        current_setpoint_.velocity.z * current_setpoint_.velocity.z);
    if (sp_speed > max_velocity_)
    {
        const double scale = max_velocity_ / sp_speed;
        current_setpoint_.velocity.x *= scale;
        current_setpoint_.velocity.y *= scale;
        current_setpoint_.velocity.z *= scale;
    }

    // Integrate position
    current_setpoint_.position.x += current_setpoint_.velocity.x * dt;
    current_setpoint_.position.y += current_setpoint_.velocity.y * dt;
    current_setpoint_.position.z += current_setpoint_.velocity.z * dt;
}

void TrajectoryGenerator::updateWithObservationPoint(
    const messages::msg::ObservationPoint& obs_pt,
    const geometry_msgs::msg::Point& drone_pos,
    double dt)
{
    if (dt <= 0.0) return;

    current_setpoint_.desired_obs_world = obs_pt.desired_observation_position;
    current_setpoint_.bearing           = obs_pt.desired_bearing_rad;

    if (!current_setpoint_.valid) {
        current_setpoint_.position = drone_pos;
        current_setpoint_.velocity = obs_pt.target_velocity;
        current_setpoint_.valid    = true;
        return;
    }

    const double err_x = obs_pt.desired_observation_position.x - current_setpoint_.position.x;
    const double err_y = obs_pt.desired_observation_position.y - current_setpoint_.position.y;
    const double err_z = obs_pt.desired_observation_position.z - current_setpoint_.position.z;

    const double rel_vel_x = current_setpoint_.velocity.x - obs_pt.target_velocity.x;
    const double rel_vel_y = current_setpoint_.velocity.y - obs_pt.target_velocity.y;
    const double rel_vel_z = current_setpoint_.velocity.z - obs_pt.target_velocity.z;

    const double wn2     = wn_ * wn_;
    const double damping = 2.0 * zeta_ * wn_;

    const double accel_x = wn2 * err_x - damping * rel_vel_x;
    const double accel_y = wn2 * err_y - damping * rel_vel_y;
    const double accel_z = wn2 * err_z - damping * rel_vel_z;

    current_setpoint_.velocity.x += accel_x * dt;
    current_setpoint_.velocity.y += accel_y * dt;
    current_setpoint_.velocity.z += accel_z * dt;

    const double sp_speed = std::sqrt(
        current_setpoint_.velocity.x * current_setpoint_.velocity.x +
        current_setpoint_.velocity.y * current_setpoint_.velocity.y +
        current_setpoint_.velocity.z * current_setpoint_.velocity.z);
    if (sp_speed > max_velocity_) {
        const double scale = max_velocity_ / sp_speed;
        current_setpoint_.velocity.x *= scale;
        current_setpoint_.velocity.y *= scale;
        current_setpoint_.velocity.z *= scale;
    }

    current_setpoint_.position.x += current_setpoint_.velocity.x * dt;
    current_setpoint_.position.y += current_setpoint_.velocity.y * dt;
    current_setpoint_.position.z += current_setpoint_.velocity.z * dt;
}

} // namespace follow_controller
