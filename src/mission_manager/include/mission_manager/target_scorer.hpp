#pragma once

#include <optional>
#include <vector>

#include "messages/msg/detection.hpp"
#include "messages/msg/target_history.hpp"

class TargetScorer
{
public:
  struct Weights
  {
    double confidence{0.35};
    double persistence{0.20};
    double age{0.20};
    double image_center{0.25};
  };

  struct ScoredTarget
  {
    uint32_t target_id{0U};
    double score{0.0};
    double confidence_score{0.0};
    double persistence_score{0.0};
    double age_score{0.0};
    double image_center_score{0.0};
  };

  void setWeights(const Weights & weights);

  ScoredTarget scoreTarget(
    const messages::msg::TargetHistory & history,
    const std::vector<messages::msg::Detection> & detections) const;

private:
  static double clamp01(double value);
  static double computeCenterScore(const messages::msg::Detection & detection);

  std::optional<messages::msg::Detection> findMatchingDetection(
    const messages::msg::TargetHistory & history,
    const std::vector<messages::msg::Detection> & detections) const;

  Weights weights_{};
};
