#pragma once

#include <cmath>
#include <algorithm>

namespace follow_controller
{

/// Critically damped velocity controller that computes linear velocity commands
/// from trajectory setpoints and error terms without oscillation or over-correction.
class VelocityController
{
public:
    VelocityController();

    void init(double kp, double ki, double kd);

    void setGains(double kp, double ki, double kd);

    void reset();

    void setSaturation(bool sat_x, bool sat_y, bool sat_z);

    void compute(
        double error_x,
        double error_y,
        double error_z,
        double dt,
        double& cmd_vx,
        double& cmd_vy,
        double& cmd_vz);

private:
    double kp_{0.5};
    double ki_{0.0};
    double kd_{0.1};
    double integral_limit_{5.0};

    double integral_x_{0.0};
    double integral_y_{0.0};
    double integral_z_{0.0};

    double prev_err_x_{0.0};
    double prev_err_y_{0.0};
    double prev_err_z_{0.0};

    bool sat_x_{false};
    bool sat_y_{false};
    bool sat_z_{false};
};

} // namespace follow_controller
