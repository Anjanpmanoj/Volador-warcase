#include "navigation_controller/search_controller.hpp"

namespace navigation_controller
{

SearchController::SearchController()
{
}

void SearchController::setParameters(double search_yaw_rate)
{
    search_yaw_rate_ = search_yaw_rate;
}

void SearchController::compute(
    double current_altitude,
    double desired_altitude,
    double& cmd_vx,
    double& cmd_vy,
    double& cmd_vz,
    double& cmd_yaw_rate)
{
    // Deterministic search motion:
    // 1. Hover horizontally
    cmd_vx = 0.0;
    cmd_vy = 0.0;

    // 2. Proportional height control to maintain search hover altitude
    double error_altitude = desired_altitude - current_altitude;
    cmd_vz = altitude_gain_ * error_altitude;

    // 3. Slow yaw scan (constant rotation rate)
    cmd_yaw_rate = search_yaw_rate_;
}

} // namespace navigation_controller
