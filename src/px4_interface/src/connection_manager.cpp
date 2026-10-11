#include "px4_interface/connection_manager.hpp"

namespace px4_interface
{

ConnectionManager::ConnectionManager()
: connection_timeout_(5.0), heartbeat_timeout_(1.0)
{
}

void ConnectionManager::init(double connection_timeout, double heartbeat_timeout)
{
    connection_timeout_ = connection_timeout;
    heartbeat_timeout_ = heartbeat_timeout;
}

void ConnectionManager::updateHeartbeat(const rclcpp::Time& stamp)
{
    last_heartbeat_time_ = stamp;
    received_first_heartbeat_ = true;
}

bool ConnectionManager::isConnected(const rclcpp::Time& current_time)
{
    if (!received_first_heartbeat_)
    {
        return false;
    }

    double elapsed = (current_time - last_heartbeat_time_).seconds();
    return elapsed <= heartbeat_timeout_;
}

} // namespace px4_interface
