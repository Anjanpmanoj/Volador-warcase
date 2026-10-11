#include "follow_controller/target_state_estimator.hpp"
#include <cmath>
#include <algorithm>

namespace follow_controller
{

TargetStateEstimator::TargetStateEstimator()
{
    reset();
}

void TargetStateEstimator::init(
    double pos_alpha,
    double vel_alpha,
    double pixel_alpha,
    double pos_jitter_deadband_m,
    double pixel_jitter_deadband_px)
{
    pos_alpha_ = pos_alpha;
    vel_alpha_ = vel_alpha;
    pixel_alpha_ = pixel_alpha;
    pos_jitter_deadband_m_ = pos_jitter_deadband_m;
    pixel_jitter_deadband_px_ = pixel_jitter_deadband_px;
    reset();
}

void TargetStateEstimator::setParameters(
    double pos_alpha,
    double vel_alpha,
    double pixel_alpha,
    double pos_jitter_deadband_m,
    double pixel_jitter_deadband_px)
{
    pos_alpha_ = pos_alpha;
    vel_alpha_ = vel_alpha;
    pixel_alpha_ = pixel_alpha;
    pos_jitter_deadband_m_ = pos_jitter_deadband_m;
    pixel_jitter_deadband_px_ = pixel_jitter_deadband_px;
}

void TargetStateEstimator::reset()
{
    valid_ = false;
    filtered_position_.x = 0.0;
    filtered_position_.y = 0.0;
    filtered_position_.z = 0.0;
    filtered_velocity_.x = 0.0;
    filtered_velocity_.y = 0.0;
    filtered_velocity_.z = 0.0;
    filtered_pixel_x_ = 320.0;
    filtered_pixel_y_ = 240.0;
    last_update_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void TargetStateEstimator::updateObservation(
    const geometry_msgs::msg::Point& obs_pos,
    const geometry_msgs::msg::Vector3& obs_vel,
    double pixel_x,
    double pixel_y,
    const rclcpp::Time& stamp)
{
    if (!valid_)
    {
        filtered_position_ = obs_pos;
        filtered_velocity_ = obs_vel;
        filtered_pixel_x_ = pixel_x;
        filtered_pixel_y_ = pixel_y;
        last_update_time_ = stamp;
        valid_ = true;
        return;
    }

    double dt = (stamp - last_update_time_).seconds();
    if (dt <= 0.0)
    {
        return;
    }
    last_update_time_ = stamp;

    // Rate-independent filter alphas using physical time constant (nominal 10Hz)
    auto get_dt_independent_alpha = [](double nominal_alpha, double step_dt) {
        if (nominal_alpha >= 1.0) return 1.0;
        if (nominal_alpha <= 0.0) return 0.0;
        double dt0 = 0.1; // 10Hz nominal rate
        double tau = dt0 * (1.0 - nominal_alpha) / nominal_alpha;
        return step_dt / (tau + step_dt);
    };

    double pos_alpha = get_dt_independent_alpha(pos_alpha_, dt);
    double vel_alpha = get_dt_independent_alpha(vel_alpha_, dt);
    double pixel_alpha = get_dt_independent_alpha(pixel_alpha_, dt);

    double dx = obs_pos.x - filtered_position_.x;
    double dy = obs_pos.y - filtered_position_.y;
    double dz = obs_pos.z - filtered_position_.z;
    const double dist_pos = std::sqrt(dx * dx + dy * dy + dz * dz);

    // Jump rejection / innovation gating (ISSUE 10):
    // Bound the maximum displacement per update to prevent sudden outlier jumps
    constexpr double kMaxPhysicalSpeed = 15.0; // m/s
    const double max_allowed_displacement = std::max(2.0, kMaxPhysicalSpeed * dt + 2.0);
    if (dist_pos > max_allowed_displacement)
    {
        double scale = max_allowed_displacement / dist_pos;
        dx *= scale;
        dy *= scale;
        dz *= scale;
    }

    if (dist_pos < pos_jitter_deadband_m_)
    {
        // Sub-deadband: very small change — use a reduced alpha
        const double small_alpha = pos_alpha * 0.15;
        filtered_position_.x += small_alpha * dx;
        filtered_position_.y += small_alpha * dy;
        filtered_position_.z += small_alpha * dz;
    }
    else
    {
        // Normal EWMA
        filtered_position_.x += pos_alpha * dx;
        filtered_position_.y += pos_alpha * dy;
        filtered_position_.z += pos_alpha * dz;
    }

    // Velocity — bounded and filtered
    geometry_msgs::msg::Vector3 bounded_vel = obs_vel;
    double vel_mag = std::sqrt(bounded_vel.x * bounded_vel.x + bounded_vel.y * bounded_vel.y + bounded_vel.z * bounded_vel.z);
    if (vel_mag > kMaxPhysicalSpeed)
    {
        double vscale = kMaxPhysicalSpeed / vel_mag;
        bounded_vel.x *= vscale;
        bounded_vel.y *= vscale;
        bounded_vel.z *= vscale;
    }
    // Ground targets have negligible vertical velocity
    bounded_vel.z = std::clamp(bounded_vel.z, -0.5, 0.5);

    filtered_velocity_.x = (1.0 - vel_alpha) * filtered_velocity_.x + vel_alpha * bounded_vel.x;
    filtered_velocity_.y = (1.0 - vel_alpha) * filtered_velocity_.y + vel_alpha * bounded_vel.y;
    filtered_velocity_.z = (1.0 - vel_alpha) * filtered_velocity_.z + vel_alpha * bounded_vel.z;

    // Pixel filtering
    const double dpx = pixel_x - filtered_pixel_x_;
    const double dpy = pixel_y - filtered_pixel_y_;
    const double dist_pixel = std::sqrt(dpx * dpx + dpy * dpy);

    if (dist_pixel >= pixel_jitter_deadband_px_)
    {
        filtered_pixel_x_ = (1.0 - pixel_alpha) * filtered_pixel_x_ + pixel_alpha * pixel_x;
        filtered_pixel_y_ = (1.0 - pixel_alpha) * filtered_pixel_y_ + pixel_alpha * pixel_y;
    }
}

void TargetStateEstimator::predict(const rclcpp::Time& stamp)
{
    if (!valid_) return;

    double dt = (stamp - last_update_time_).seconds();
    if (dt <= 0.0) return;
    last_update_time_ = stamp;

    // Decay the predicted velocity toward zero to stop aggressive pursuit
    constexpr double kVelocityDecayTau = 1.0; // 1 second time constant
    double decay = std::exp(-dt / kVelocityDecayTau);
    filtered_velocity_.x *= decay;
    filtered_velocity_.y *= decay;
    filtered_velocity_.z *= decay;

    filtered_position_.x += filtered_velocity_.x * dt;
    filtered_position_.y += filtered_velocity_.y * dt;
    filtered_position_.z += filtered_velocity_.z * dt;
}

} // namespace follow_controller
