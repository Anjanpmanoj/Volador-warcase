#ifndef MISSION_MANAGER_CONFIDENCE_SCORING_STRATEGY_HPP_
#define MISSION_MANAGER_CONFIDENCE_SCORING_STRATEGY_HPP_

#include "mission_manager/scoring_strategy.hpp"

class ConfidenceScoringStrategy : public ScoringStrategy
{
public:
  double scoreTarget(
    const messages::msg::TrackedTarget & target,
    const messages::msg::TargetHistory & /*history*/) const override
  {
    return static_cast<double>(target.confidence);
  }
};

#endif  // MISSION_MANAGER_CONFIDENCE_SCORING_STRATEGY_HPP_
