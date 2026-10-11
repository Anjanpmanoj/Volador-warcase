#include "mission_manager/target_scorer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
double squaredDistance(double ax, double ay, double bx, double by)
{
  const double dx = ax - bx;
  const double dy = ay - by;
  return (dx * dx) + (dy * dy);
}
}  // namespace

void TargetScorer::setWeights(const Weights & weights)
{
  weights_ = weights;
}

TargetScorer::ScoredTarget TargetScorer::scoreTarget(
  const messages::msg::TargetHistory & history,
  const std::vector<messages::msg::Detection> & detections) const
{
  ScoredTarget scored{};
  scored.target_id = history.target_id;

  if (history.history.empty()) {
    return scored;
  }

  const auto & latest = history.history.back();
  scored.confidence_score = clamp01(static_cast<double>(latest.confidence));
  scored.persistence_score = clamp01(static_cast<double>(history.history.size()) / 15.0);
  scored.age_score = clamp01(static_cast<double>(history.total_lifetime) / 20.0);
  scored.image_center_score = 0.5;

  if (const auto detection = findMatchingDetection(history, detections); detection.has_value()) {
    scored.image_center_score = computeCenterScore(*detection);
    scored.confidence_score = clamp01((scored.confidence_score * 0.6) + (detection->confidence * 0.4));
  }

  scored.score =
    (weights_.confidence * scored.confidence_score) +
    (weights_.persistence * scored.persistence_score) +
    (weights_.age * scored.age_score) +
    (weights_.image_center * scored.image_center_score);
  return scored;
}

double TargetScorer::clamp01(double value)
{
  return std::clamp(value, 0.0, 1.0);
}

double TargetScorer::computeCenterScore(const messages::msg::Detection & detection)
{
  const double dx = static_cast<double>(detection.bbox_center_x) - 0.5;
  const double dy = static_cast<double>(detection.bbox_center_y) - 0.5;
  constexpr double max_distance = 0.5 * 0.5 + 0.5 * 0.5;
  return clamp01(1.0 - std::sqrt((dx * dx) + (dy * dy)) / std::sqrt(max_distance));
}

std::optional<messages::msg::Detection> TargetScorer::findMatchingDetection(
  const messages::msg::TargetHistory & history,
  const std::vector<messages::msg::Detection> & detections) const
{
  if (history.history.empty()) {
    return std::nullopt;
  }

  const auto & latest = history.history.back();
  bool found = false;
  double best_distance = std::numeric_limits<double>::max();
  messages::msg::Detection best_match;

  for (const auto & detection : detections) {
    if (detection.class_id != latest.class_id) {
      continue;
    }

    const double current_distance = squaredDistance(
      detection.bbox_center_x,
      detection.bbox_center_y,
      latest.position.x,
      latest.position.y);

    if (!found || current_distance < best_distance) {
      found = true;
      best_distance = current_distance;
      best_match = detection;
    }
  }

  if (!found) {
    return std::nullopt;
  }

  return best_match;
}
