#pragma once

#include <string>

namespace target_database
{

class EventManager
{
public:

    EventManager();

    void publishTrackCreated(uint32_t track_id);

    void publishTrackUpdated(uint32_t track_id);

    void publishTrackRemoved(uint32_t track_id);

    void publishLog(const std::string& message);

};

}