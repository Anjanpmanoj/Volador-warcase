#pragma once

#include <string>

namespace target_database
{

class HealthManager
{
public:

    HealthManager();

    void publishHealthy();

    void publishWarning(const std::string& warning_message);

    void publishError(const std::string& error_message);

    void publishHeartbeat();

};

}