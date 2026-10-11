#pragma once

#include <unordered_map>

#include "target_database/target_record.hpp"

namespace target_database
{

class TargetStore
{
public:

    TargetStore();

    void addTrack(const TargetRecord& target);

    void updateTrack(const TargetRecord& target);

    void removeTrack(uint32_t track_id);

    bool hasTrack(uint32_t track_id) const;

    TargetRecord& getTrack(uint32_t track_id);

private:

    std::unordered_map<uint32_t, TargetRecord> targets_;
};

}