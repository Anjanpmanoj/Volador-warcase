#ifndef MISSION_MANAGER_TRANSITION_MANAGER_HPP_
#define MISSION_MANAGER_TRANSITION_MANAGER_HPP_

#include "messages/msg/system_event.hpp"

class TransitionManager
{
public:
  static constexpr uint32_t IDLE = 0U;
  static constexpr uint32_t TRACK = 2U;
  static constexpr uint32_t SEARCH = 5U;

  bool canTransition(uint32_t current_state, uint32_t next_state) const;

  uint32_t getNextState(uint32_t current_state, const messages::msg::SystemEvent & event) const;
};

#endif  // MISSION_MANAGER_TRANSITION_MANAGER_HPP_
