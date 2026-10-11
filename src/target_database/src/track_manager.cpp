#include "target_database/track_manager.hpp"

namespace target_database
{

TrackManager::TrackManager(
    TargetStore& target_store,
    HistoryManager& history_manager,
    AgeManager& age_manager)
    :
    target_store_(target_store),
    history_manager_(history_manager),
    age_manager_(age_manager)
{
}

void TrackManager::createTrack(
    const TargetRecord& target)
{
    target_store_.addTrack(target);
}

void TrackManager::updateTrack(
    const TargetRecord& target)
{
    target_store_.updateTrack(target);
}

void TrackManager::removeTrack(
    uint32_t track_id)
{
    target_store_.removeTrack(track_id);
}

}