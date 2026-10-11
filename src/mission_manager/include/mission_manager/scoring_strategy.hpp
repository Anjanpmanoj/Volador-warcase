#ifndef MISSION_MANAGER_SCORING_STRATEGY_HPP_
#define MISSION_MANAGER_SCORING_STRATEGY_HPP_

#include "messages/msg/tracked_target.hpp"
#include "messages/msg/target_history.hpp"

class ScoringStrategy
{
public:
  virtual ~ScoringStrategy() = default;

  virtual double scoreTarget(
    const messages::msg::TrackedTarget & target,
    const messages::msg::TargetHistory & history) const = 0;
};

#endif  // MISSION_MANAGER_SCORING_STRATEGY_HPP_
