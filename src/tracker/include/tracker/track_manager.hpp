#pragma once

#include <memory>
#include <vector>
#include <string>

#include "tf2_ros/buffer.h"
#include "messages/msg/detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tracker/association_manager.hpp"
#include "tracker/event_manager.hpp"
#include "tracker/log_manager.hpp"
#include "tracker/tracker.hpp"
#include "tracker/velocity_estimator.hpp"
#include "tracker/itracker.hpp"

namespace tracker
{

enum class TrackingState
{
    IDLE,
    ACQUIRE,
    TRACKING,
    LOST,
    REACQUIRE
};

class TrackManager
{
public:
    TrackManager(rclcpp::Node* node, EventManager* event_mgr, LogManager* log_mgr);

    void init(double association_threshold,
              double max_track_age,
              int    min_confirmed_frames,
              int    velocity_window,
              double new_track_confidence_threshold,
              double duplicate_iou_threshold,
              int    max_history_size,
              double operator_loss_timeout,
              double kalman_process_noise_std   = 0.5,
              double kalman_measurement_noise_std = 0.3,
              double bbox_smoothing_alpha       = 0.5,
              double world_gate_m               = 8.0,
              bool   debug_association          = false);

    void update(const std::vector<messages::msg::Detection>& detections,
                const rclcpp::Time& stamp,
                uint32_t selected_target_id,
                const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                const sensor_msgs::msg::Image::ConstSharedPtr& image = nullptr);

    const std::vector<Track>& getTracks() const;

    TargetState getLockedTargetState() const;
    TrackingState getTrackingState() const;
    std::string getTrackingStateName() const;

private:
    void updateState(uint32_t selected_target_id, const rclcpp::Time& stamp);
    bool findReacquisitionCandidate(const std::vector<messages::msg::Detection>& detections, TargetDetection& candidate) const;

    // Predict every active track's KF state to the current timestamp.
    void predictAllTracks(const rclcpp::Time& stamp);

    // Initialise the Kalman filter for a newly created track.
    void initKalman(Track& track);

    // Apply the KF correction step after a match.
    void correctKalman(Track& track, const messages::msg::Detection& detection);

    void updateMatchedTrack(Track& track, const messages::msg::Detection& detection, const rclcpp::Time& stamp);
    void createTrack(const messages::msg::Detection& detection, const rclcpp::Time& stamp);
    void pruneLostTracks(const rclcpp::Time& stamp, uint32_t selected_target_id);
    float fuseConfidence(const Track& track, float detection_confidence) const;
    bool isDuplicateDetection(const messages::msg::Detection& candidate,
                              const std::vector<messages::msg::Detection>& accepted) const;
    bool isDuplicateTrackCandidate(const messages::msg::Detection& detection) const;

    rclcpp::Node*     node_;
    EventManager*     event_mgr_;
    LogManager*       log_mgr_;
    AssociationManager association_mgr_;
    VelocityEstimator  velocity_estimator_;

    // Tracker interface and state machine
    std::unique_ptr<ITracker> tracker_;
    TrackingState state_{TrackingState::IDLE};
    uint32_t locked_target_id_{0U};
    std::string locked_class_name_;
    uint32_t locked_class_id_{0U};
    geometry_msgs::msg::Point last_known_position_;
    rclcpp::Time last_seen_time_;

    double max_track_age_{2.0};
    double operator_loss_timeout_{10.0};
    int    min_confirmed_frames_{3};
    double new_track_confidence_threshold_{0.3};
    double duplicate_iou_threshold_{0.85};
    size_t max_history_size_{20U};
    uint32_t next_track_id_{1U};
    uint32_t global_detection_counter_{1U};

    double kalman_process_noise_std_{0.5};
    double kalman_measurement_noise_std_{0.3};
    double bbox_smoothing_alpha_{0.5};
    double world_gate_m_{8.0};
    bool debug_association_{false};

    std::vector<Track> tracks_;
};

}  // namespace tracker
