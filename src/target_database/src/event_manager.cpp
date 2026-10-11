#include "target_database/event_manager.hpp"

namespace target_database
{

EventManager::EventManager()
{
}

void EventManager::publishTrackCreated(uint32_t track_id)
{
}

void EventManager::publishTrackUpdated(uint32_t track_id)
{
}

void EventManager::publishTrackRemoved(uint32_t track_id)
{
}

void EventManager::publishLog(const std::string& message)
{
}

}