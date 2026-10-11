#include "follow_controller/velocity_controller.hpp"

namespace follow_controller
{

VelocityController::VelocityController()
: kp_(0.0), ki_(0.0), kd_(0.0),
  integral_x_(0.0), integral_y_(0.0), integral_z_(0.0),
  prev_err_x_(0.0), prev_err_y_(0.0), prev_err_z_(0.0),
  sat_x_(false), sat_y_(false), sat_z_(false)
{
}

void VelocityController::init(double kp, double ki, double kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    reset();
}

void VelocityController::setGains(double kp, double ki, double kd)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void VelocityController::reset()
{
    integral_x_ = 0.0;
    integral_y_ = 0.0;
    integral_z_ = 0.0;
    prev_err_x_ = 0.0;
    prev_err_y_ = 0.0;
    prev_err_z_ = 0.0;
    sat_x_ = false;
    sat_y_ = false;
    sat_z_ = false;
}

void VelocityController::setSaturation(bool sat_x, bool sat_y, bool sat_z)
{
    sat_x_ = sat_x;
    sat_y_ = sat_y;
    sat_z_ = sat_z;
}

void VelocityController::compute(
    double error_x,
    double error_y,
    double error_z,
    double dt,
    double& cmd_vx,
    double& cmd_vy,
    double& cmd_vz)
{
    if (dt <= 0.0)
    {
        cmd_vx = 0.0;
        cmd_vy = 0.0;
        cmd_vz = 0.0;
        return;
    }

    if (ki_ > 0.0)
    {
        if (!sat_x_ || (error_x * integral_x_ < 0.0))
        {
            integral_x_ = std::clamp(integral_x_ + error_x * dt, -integral_limit_, integral_limit_);
        }
        if (!sat_y_ || (error_y * integral_y_ < 0.0))
        {
            integral_y_ = std::clamp(integral_y_ + error_y * dt, -integral_limit_, integral_limit_);
        }
        if (!sat_z_ || (error_z * integral_z_ < 0.0))
        {
            integral_z_ = std::clamp(integral_z_ + error_z * dt, -integral_limit_, integral_limit_);
        }
    }
    else
    {
        integral_x_ = 0.0;
        integral_y_ = 0.0;
        integral_z_ = 0.0;
    }

    double deriv_x = (error_x - prev_err_x_) / dt;
    double deriv_y = (error_y - prev_err_y_) / dt;
    double deriv_z = (error_z - prev_err_z_) / dt;

    prev_err_x_ = error_x;
    prev_err_y_ = error_y;
    prev_err_z_ = error_z;

    cmd_vx = kp_ * error_x + ki_ * integral_x_ + kd_ * deriv_x;
    cmd_vy = kp_ * error_y + ki_ * integral_y_ + kd_ * deriv_y;
    cmd_vz = kp_ * error_z + ki_ * integral_z_ + kd_ * deriv_z;
}

} // namespace follow_controller
