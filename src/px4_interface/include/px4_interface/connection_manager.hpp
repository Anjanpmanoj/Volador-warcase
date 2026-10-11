#pragma once

#include "rclcpp/time.hpp"

namespace px4_interface
{

class ConnectionManager
{
public:

    ConnectionManager();

    void init(double connection_timeout, double heartbeat_timeout);

    void updateHeartbeat(const rclcpp::Time& stamp);

    bool isConnected(const rclcpp::Time& current_time);

private:

    double connection_timeout_;

    double heartbeat_timeout_;

    rclcpp::Time last_heartbeat_time_{0};

    bool received_first_heartbeat_{false};
};

} // namespace px4_interface
