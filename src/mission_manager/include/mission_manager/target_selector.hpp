#ifndef MISSION_MANAGER_TARGET_SELECTOR_HPP_
#define MISSION_MANAGER_TARGET_SELECTOR_HPP_

#include <memory>
#include <optional>
#include <vector>
#include <map>

#include "rclcpp/rclcpp.hpp"
#include "messages/msg/tracked_target.hpp"
#include "messages/msg/target_history.hpp"
#include "mission_manager/scoring_strategy.hpp"

class TargetSelector
{
public:
  explicit TargetSelector(std::shared_ptr<ScoringStrategy> strategy);

  std::optional<messages::msg::TrackedTarget> selectBestTarget(
    const std::vector<messages::msg::TrackedTarget> & targets,
    const std::map<uint32_t, messages::msg::TargetHistory> & histories,
    double minimum_confidence,
    double max_target_age,
    const rclcpp::Time & now_time) const;

private:
  std::shared_ptr<ScoringStrategy> strategy_;
};

#endif  // MISSION_MANAGER_TARGET_SELECTOR_HPP_
