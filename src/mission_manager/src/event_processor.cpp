#include "mission_manager/event_processor.hpp"

EventProcessor::EventProcessor()
{
}

messages::msg::SystemEvent
EventProcessor::processEvent(
  const messages::msg::SystemEvent & event)
{
  return event;
}
