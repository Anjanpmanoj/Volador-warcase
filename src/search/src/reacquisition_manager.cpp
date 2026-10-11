#include "search/reacquisition_manager.hpp"

ReacquisitionManager::ReacquisitionManager()
{

}

bool ReacquisitionManager::detectReacquisition(
  const messages::msg::TargetHistory & history,
  uint32_t target_id)
{
  if (history.target_id != target_id) {
    return false;
  }

  if (history.terminated) {
    return false;
  }

  if (history.history.empty()) {
    return false;
  }

  // If target has been seen recently and tracker confidence is high
  const auto & latest = history.history.back();
  if (latest.confidence > 0.5f) {
    return true;
  }

  return false;
}
