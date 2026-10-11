#pragma once

namespace follow_controller
{

class YawController
{
public:

    YawController();

    void init(double kp, double ki, double kd);

    void reset();

    void setFilterTimeConstant(double tau);

    double compute(double yaw_error, double dt);

    double computeImageCentering(
        double error_x,
        double kp_yaw_image,
        double deadband_outer,
        double deadband_inner,
        double smooth_factor,
        double max_yaw_rate,
        double dt);

private:

    double kp_, ki_, kd_;

    double integral_;

    double prev_error_;

    bool is_centering_yaw_{false};

    double smoothed_yaw_rate_{0.0};

    double filter_time_constant_{0.566667};
};

} // namespace follow_controller
