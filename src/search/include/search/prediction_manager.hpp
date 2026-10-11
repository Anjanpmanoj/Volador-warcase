#pragma once

#include "messages/msg/target_history.hpp"

struct PredictedPosition
{
  double x;
  double y;
  double z;
};

class PredictionManager
{
public:
  PredictionManager();

  PredictedPosition predict(
    const messages::msg::TargetHistory & history,
    double prediction_horizon);

};
