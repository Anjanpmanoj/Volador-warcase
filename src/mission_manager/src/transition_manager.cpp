#include "mission_manager/transition_manager.hpp"
#include "mission_manager/event_ids.hpp"

bool TransitionManager::canTransition(uint32_t current_state, uint32_t next_state) const
{
  (void)current_state;
  if (next_state != IDLE && next_state != TRACK && next_state != SEARCH) {
    return false;
  }
  return true;
}

uint32_t TransitionManager::getNextState(uint32_t current_state, const messages::msg::SystemEvent & event) const
{
  switch (event.event_type) {
    case EventID::TARGET_SELECTED:
    case EventID::TRACK_CREATED:
    case EventID::TARGET_REACQUIRED:
      return TRACK;
    case EventID::TARGET_LOST:
      return SEARCH;
    case EventID::SEARCH_STARTED:
      return SEARCH;
    case EventID::SEARCH_ABORTED:
    case EventID::PATROL_RESUMED:
      return IDLE;
    default:
      return current_state;
  }
}
