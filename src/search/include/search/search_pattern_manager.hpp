#pragma once

#include <string>
#include "messages/msg/search_command.hpp"
#include "search/prediction_manager.hpp"

class SearchPatternManager
{
public:
  SearchPatternManager();

  messages::msg::SearchCommand generateSearchCommand(
    uint32_t target_id,
    const PredictedPosition & prediction,
    float search_radius,
    float timeout_seconds,
    double elapsed_time,
    const std::string & pattern_type);

};
