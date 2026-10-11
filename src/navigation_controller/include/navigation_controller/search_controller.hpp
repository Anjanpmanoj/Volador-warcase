#pragma once

namespace navigation_controller
{

class SearchController
{
public:
    SearchController();

    /**
     * @brief Configure search parameters.
     */
    void setParameters(double search_yaw_rate);

    /**
     * @brief Computes velocities and yaw rate to perform search.
     * @param current_altitude UAV current height/altitude (m)
     * @param desired_altitude UAV desired search/hover altitude (m)
     * @param cmd_vx Output forward velocity command (m/s)
     * @param cmd_vy Output lateral velocity command (m/s)
     * @param cmd_vz Output vertical velocity command (m/s)
     * @param cmd_yaw_rate Output angular yaw rate command (rad/s)
     */
    void compute(
        double current_altitude,
        double desired_altitude,
        double& cmd_vx,
        double& cmd_vy,
        double& cmd_vz,
        double& cmd_yaw_rate);

private:
    double search_yaw_rate_{0.2};
    double altitude_gain_{0.5}; // centering gain for altitude
};

} // namespace navigation_controller
