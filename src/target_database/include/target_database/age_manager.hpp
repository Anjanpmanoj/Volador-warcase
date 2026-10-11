#pragma once

#include "target_database/target_record.hpp"

namespace target_database
{

class AgeManager
{
public:

    AgeManager();

    void incrementAge(TargetRecord& target);

    void updateTimestamp(
        TargetRecord& target,
        const builtin_interfaces::msg::Time& timestamp);

    bool isExpired(
        const TargetRecord& target,
        double current_time_sec,
        double timeout_sec);
};

}