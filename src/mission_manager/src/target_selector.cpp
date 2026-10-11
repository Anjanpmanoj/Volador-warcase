#include "mission_manager/target_selector.hpp"

#include <cmath>
#include <limits>

TargetSelector::TargetSelector(std::shared_ptr<ScoringStrategy> strategy)
: strategy_(std::move(strategy))
{
}

std::optional<messages::msg::TrackedTarget> TargetSelector::selectBestTarget(
  const std::vector<messages::msg::TrackedTarget> & targets,
  const std::map<uint32_t, messages::msg::TargetHistory> & histories,
  double minimum_confidence,
  double max_target_age,
  const rclcpp::Time & now_time) const
{
  if (targets.empty() || !strategy_) {
    return std::nullopt;
  }

  std::optional<messages::msg::TrackedTarget> best_target;
  double best_score = -std::numeric_limits<double>::infinity();

  for (const auto & target : targets) {
    if (target.confidence < minimum_confidence) {
      continue;
    }

    const auto it = histories.find(target.target_id);
    messages::msg::TargetHistory dummy_history;
    const auto & history = (it != histories.end()) ? it->second : dummy_history;

    if (it != histories.end()) {
      if (history.terminated) {
        continue;
      }
      const rclcpp::Time stamp(history.header.stamp);
      if (stamp.nanoseconds() > 0 && (now_time - stamp).seconds() > max_target_age) {
        continue;
      }
    }

    double score = strategy_->scoreTarget(target, history);

    if (!best_target.has_value()) {
      best_target = target;
      best_score = score;
    } else {
      if (score > best_score) {
        best_target = target;
        best_score = score;
      } else if (std::abs(score - best_score) < 1e-6) {
        if (target.target_id < best_target->target_id) {
          best_target = target;
          best_score = score;
        }
      }
    }
  }

  return best_target;
}
