#include "target_database/target_store.hpp"

namespace target_database
{

TargetStore::TargetStore()
{
}

void TargetStore::addTrack(const TargetRecord& target)
{
    targets_[target.track_id] = target;
}

void TargetStore::updateTrack(const TargetRecord& target)
{
    targets_[target.track_id] = target;
}

void TargetStore::removeTrack(uint32_t track_id)
{
    targets_.erase(track_id);
}

bool TargetStore::hasTrack(uint32_t track_id) const
{
    return targets_.find(track_id) != targets_.end();
}

TargetRecord& TargetStore::getTrack(uint32_t track_id)
{
    return targets_.at(track_id);
}

}