#ifndef MISSION_MANAGER_EVENT_PROCESSOR_HPP_
#define MISSION_MANAGER_EVENT_PROCESSOR_HPP_

#include "messages/msg/system_event.hpp"

class EventProcessor
{
public:
  EventProcessor();

  messages::msg::SystemEvent processEvent(
    const messages::msg::SystemEvent & event);
};

#endif
