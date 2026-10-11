#pragma once

#include "target_database/target_store.hpp"
#include "target_database/history_manager.hpp"
#include "target_database/age_manager.hpp"

namespace target_database
{

class TrackManager
{
public:

    TrackManager(
        TargetStore& target_store,
        HistoryManager& history_manager,
        AgeManager& age_manager);

    void createTrack(const TargetRecord& target);

    void updateTrack(const TargetRecord& target);

    void removeTrack(uint32_t track_id);

private:

    TargetStore& target_store_;

    HistoryManager& history_manager_;

    AgeManager& age_manager_;
};

}