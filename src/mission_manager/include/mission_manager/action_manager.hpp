#ifndef MISSION_MANAGER_ACTION_MANAGER_HPP_
#define MISSION_MANAGER_ACTION_MANAGER_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "messages/action/follow_target.hpp"
#include "messages/action/search_target.hpp"

class ActionManager
{
public:
  using FollowTarget = messages::action::FollowTarget;
  using SearchTarget = messages::action::SearchTarget;

  using FollowGoalHandle =
    rclcpp_action::ClientGoalHandle<FollowTarget>;

  using SearchGoalHandle =
    rclcpp_action::ClientGoalHandle<SearchTarget>;

  explicit ActionManager(
    rclcpp::Node::SharedPtr node);

  void sendFollowGoal(
    uint32_t target_id,
    float desired_distance);

  void sendSearchGoal(
    uint32_t target_id,
    double x,
    double y,
    double z,
    float radius);

  void cancelFollowGoal();

  void cancelSearchGoal();

  bool isSearchGoalActive() const;

private:
  rclcpp::Node::SharedPtr node_;

  rclcpp_action::Client<FollowTarget>::SharedPtr
    follow_client_;

  rclcpp_action::Client<SearchTarget>::SharedPtr
    search_client_;

  FollowGoalHandle::SharedPtr follow_goal_handle_;

  SearchGoalHandle::SharedPtr search_goal_handle_;

  void followFeedbackCallback(
    FollowGoalHandle::SharedPtr,
    const std::shared_ptr<
      const FollowTarget::Feedback> feedback);

  void searchFeedbackCallback(
    SearchGoalHandle::SharedPtr,
    const std::shared_ptr<
      const SearchTarget::Feedback> feedback);

  void followResultCallback(
    const FollowGoalHandle::WrappedResult & result);

  void searchResultCallback(
    const SearchGoalHandle::WrappedResult & result);
};

#endif
