#include "px4_interface/connection_monitor.hpp"

namespace px4_interface
{

void ConnectionMonitor::configure(double heartbeat_timeout)
{
    heartbeat_timeout_ = heartbeat_timeout;
}

void ConnectionMonitor::updateHeartbeat(const rclcpp::Time& stamp)
{
    last_heartbeat_time_ = stamp;
    received_first_heartbeat_ = true;
}

void ConnectionMonitor::checkConnection(const rclcpp::Time& current_time,
                                        const std::function<void()>& on_connected,
                                        const std::function<void()>& on_disconnected)
{
    if (first_check_time_.nanoseconds() == 0)
    {
        first_check_time_ = current_time;
    }

    if (!received_first_heartbeat_)
    {
        double elapsed_since_start = (current_time - first_check_time_).seconds();
        if (elapsed_since_start > startup_timeout_ && !logged_startup_warning_)
        {
            logged_startup_warning_ = true;
            if (on_disconnected) { on_disconnected(); }
        }
        return;
    }

    double elapsed = (current_time - last_heartbeat_time_).seconds();
    bool now_connected = (elapsed <= heartbeat_timeout_);

    if (now_connected && !connected_)
    {
        connected_ = true;
        if (on_connected) { on_connected(); }
    }
    else if (!now_connected && connected_)
    {
        connected_ = false;
        if (on_disconnected) { on_disconnected(); }
    }
}

} // namespace px4_interface
