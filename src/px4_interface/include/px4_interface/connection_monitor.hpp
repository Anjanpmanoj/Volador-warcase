#pragma once

#include "rclcpp/rclcpp.hpp"
#include <functional>

namespace px4_interface
{

class ConnectionMonitor
{
public:
    ConnectionMonitor() = default;

    void configure(double heartbeat_timeout);

    void updateHeartbeat(const rclcpp::Time& stamp);

    void checkConnection(const rclcpp::Time& current_time,
                         const std::function<void()>& on_connected,
                         const std::function<void()>& on_disconnected);

    bool isConnected() const { return connected_; }

private:
    double heartbeat_timeout_ = 1.5;
    rclcpp::Time last_heartbeat_time_{0, 0, RCL_ROS_TIME};
    bool received_first_heartbeat_ = false;
    bool connected_ = false;
    rclcpp::Time first_check_time_{0, 0, RCL_ROS_TIME};
    double startup_timeout_{10.0};
    bool logged_startup_warning_ = false;
};

} // namespace px4_interface
