#include "follow_controller/yaw_controller.hpp"
#include <cmath>
#include <algorithm>

namespace follow_controller
{

YawController::YawController()
: kp_(0.0), ki_(0.0), kd_(0.0),
  integral_(0.0), prev_error_(0.0),
  is_centering_yaw_(false), smoothed_yaw_rate_(0.0),
  filter_time_constant_(0.566667)
{
}

void YawController::init(double kp, double ki, double kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    reset();
}

void YawController::reset()
{
    integral_ = 0.0;
    prev_error_ = 0.0;
    is_centering_yaw_ = false;
    smoothed_yaw_rate_ = 0.0;
}

void YawController::setFilterTimeConstant(double tau)
{
    filter_time_constant_ = tau;
}

double YawController::compute(double yaw_error, double dt)
{
    if (dt <= 0.0)
    {
        return smoothed_yaw_rate_;
    }

    integral_ += yaw_error * dt;
    integral_ = std::clamp(integral_, -1.0, 1.0);
    double derivative = (yaw_error - prev_error_) / dt;
    prev_error_ = yaw_error;

    double target_yaw_rate = kp_ * yaw_error + ki_ * integral_ + kd_ * derivative;
    double alpha = dt / (filter_time_constant_ + dt);
    smoothed_yaw_rate_ = (1.0 - alpha) * smoothed_yaw_rate_ + alpha * target_yaw_rate;
    return smoothed_yaw_rate_;
}

double YawController::computeImageCentering(
    double error_x,
    double kp_yaw_image,
    double deadband_outer,
    double deadband_inner,
    double smooth_factor,
    double max_yaw_rate,
    double dt)
{
    if (dt <= 0.0)
    {
        return smoothed_yaw_rate_;
    }

    double abs_error = std::abs(error_x);

    // Hysteresis logic
    if (is_centering_yaw_)
    {
        if (abs_error <= deadband_inner)
        {
            is_centering_yaw_ = false;
        }
    }
    else
    {
        if (abs_error > deadband_outer)
        {
            is_centering_yaw_ = true;
        }
    }

    double target_yaw_rate = 0.0;
    if (is_centering_yaw_)
    {
        // Soft deadband error subtraction to avoid abrupt steps
        double eff_err = (error_x > 0.0) ? (abs_error - deadband_inner) : -(abs_error - deadband_inner);
        // Target is to the right (error_x > 0) -> turn clockwise (negative yaw rate)
        // Target is to the left (error_x < 0) -> turn counter-clockwise (positive yaw rate)
        target_yaw_rate = -kp_yaw_image * eff_err;
    }

    // Low-pass filter (exponential moving average)
    double alpha = smooth_factor;
    if (smooth_factor > 0.0 && smooth_factor < 1.0) {
        double tau = 0.1 * (1.0 - smooth_factor) / smooth_factor;
        alpha = dt / (tau + dt);
    }
    smoothed_yaw_rate_ = (1.0 - alpha) * smoothed_yaw_rate_ + alpha * target_yaw_rate;

    // Rate limit
    smoothed_yaw_rate_ = std::clamp(smoothed_yaw_rate_, -max_yaw_rate, max_yaw_rate);

    return smoothed_yaw_rate_;
}

} // namespace follow_controller
