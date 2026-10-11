#ifndef MISSION_MANAGER_STATE_MACHINE_HPP_
#define MISSION_MANAGER_STATE_MACHINE_HPP_

#include "builtin_interfaces/msg/time.hpp"
#include "messages/msg/mission_state.hpp"

class StateMachine
{
public:
  static constexpr uint32_t IDLE = 0U;
  static constexpr uint32_t TRACK = 2U;
  static constexpr uint32_t SEARCH = 5U;

  StateMachine();

  const messages::msg::MissionState & getCurrentState() const;

  bool transitionTo(uint32_t next_state, const builtin_interfaces::msg::Time & stamp);

private:
  messages::msg::MissionState current_state_;
};

#endif  // MISSION_MANAGER_STATE_MACHINE_HPP_
