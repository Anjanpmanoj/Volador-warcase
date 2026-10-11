#ifndef MISSION_MANAGER_EVENT_IDS_HPP_
#define MISSION_MANAGER_EVENT_IDS_HPP_

namespace EventID
{
constexpr uint32_t TARGET_DETECTED = 0;
constexpr uint32_t TRACK_CREATED = 1;
constexpr uint32_t TARGET_SELECTED = 2;
constexpr uint32_t TARGET_LOST = 3;
constexpr uint32_t SEARCH_STARTED = 4;
constexpr uint32_t TARGET_REACQUIRED = 5;
constexpr uint32_t SEARCH_ABORTED = 6;
constexpr uint32_t PATROL_RESUMED = 7;
constexpr uint32_t REACQUIRE_TIMEOUT = 8;
}

#endif
