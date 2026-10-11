#include "target_database/age_manager.hpp"

namespace target_database
{

AgeManager::AgeManager()
{
}

void AgeManager::incrementAge(TargetRecord& target)
{
    target.track_age++;
}

void AgeManager::updateTimestamp(
    TargetRecord& target,
    const builtin_interfaces::msg::Time& timestamp)
{
    target.last_update = timestamp;
}

bool AgeManager::isExpired(
    const TargetRecord& target,
    double current_time_sec,
    double timeout_sec)
{
    double last_update_sec =
        target.last_update.sec +
        target.last_update.nanosec * 1e-9;

    return (current_time_sec - last_update_sec) > timeout_sec;
}

}