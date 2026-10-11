#include "target_database/history_manager.hpp"

namespace target_database
{

HistoryManager::HistoryManager()
{
}

void HistoryManager::appendPosition(
    TargetRecord& target,
    const geometry_msgs::msg::Point& position)
{
    target.position_history.push_back(position);
}

void HistoryManager::appendVelocity(
    TargetRecord& target,
    const geometry_msgs::msg::Vector3& velocity)
{
    target.velocity_history.push_back(velocity);
}

void HistoryManager::appendConfidence(
    TargetRecord& target,
    float confidence)
{
    target.confidence_history.push_back(confidence);
}

void HistoryManager::trimHistory(
    TargetRecord& target,
    std::size_t max_history_length)
{
    while (target.position_history.size() > max_history_length)
    {
        target.position_history.erase(target.position_history.begin());
    }

    while (target.velocity_history.size() > max_history_length)
    {
        target.velocity_history.erase(target.velocity_history.begin());
    }

    while (target.confidence_history.size() > max_history_length)
    {
        target.confidence_history.erase(target.confidence_history.begin());
    }
}

}