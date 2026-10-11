#include "search/prediction_manager.hpp"

PredictionManager::PredictionManager()
{

}

PredictedPosition PredictionManager::predict(
  const messages::msg::TargetHistory & history,
  double prediction_horizon)
{
  PredictedPosition prediction;

  prediction.x = 0.0;
  prediction.y = 0.0;
  prediction.z = 0.0;

  if (!history.history.empty()) {
    const auto & latest_target =
      history.history.back();

    prediction.x =
      latest_target.position.x + latest_target.velocity.x * prediction_horizon;

    prediction.y =
      latest_target.position.y + latest_target.velocity.y * prediction_horizon;

    prediction.z =
      latest_target.position.z + latest_target.velocity.z * prediction_horizon;
  }

  return prediction;
}
