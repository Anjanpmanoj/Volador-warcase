#include "target_database/health_manager.hpp"

namespace target_database
{

HealthManager::HealthManager()
{
}

void HealthManager::publishHealthy()
{
}

void HealthManager::publishWarning(
    const std::string& warning_message)
{
}

void HealthManager::publishError(
    const std::string& error_message)
{
}

void HealthManager::publishHeartbeat()
{
}

}