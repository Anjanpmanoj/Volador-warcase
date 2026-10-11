#pragma once

#include "messages/msg/target_history.hpp"

class ReacquisitionManager
{
public:
  ReacquisitionManager();

  bool detectReacquisition(
    const messages::msg::TargetHistory & history,
    uint32_t target_id);
};
