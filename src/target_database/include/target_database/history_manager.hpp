#pragma once

#include "target_database/target_record.hpp"

namespace target_database
{

class HistoryManager
{
public:

    HistoryManager();

    void appendPosition(
        TargetRecord& target,
        const geometry_msgs::msg::Point& position);

    void appendVelocity(
        TargetRecord& target,
        const geometry_msgs::msg::Vector3& velocity);

    void appendConfidence(
        TargetRecord& target,
        float confidence);

    void trimHistory(
        TargetRecord& target,
        std::size_t max_history_length);
};

}