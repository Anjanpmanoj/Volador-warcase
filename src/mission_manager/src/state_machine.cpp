#include "mission_manager/state_machine.hpp"

StateMachine::StateMachine()
{
  current_state_.interface_version = 1;
  current_state_.current_state = IDLE;
  current_state_.previous_state = IDLE;
}

const messages::msg::MissionState & StateMachine::getCurrentState() const
{
  return current_state_;
}

bool StateMachine::transitionTo(uint32_t next_state, const builtin_interfaces::msg::Time & stamp)
{
  if (current_state_.current_state == next_state) {
    return false;
  }

  current_state_.previous_state = current_state_.current_state;
  current_state_.current_state = next_state;
  current_state_.header.stamp = stamp;
  current_state_.state_entry_time = stamp;
  current_state_.interface_version = 1;
  return true;
}
