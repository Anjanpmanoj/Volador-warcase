#pragma once

#include "tracker/itracker.hpp"
#include "tracker/tracker.hpp"
#include "tracker/association_manager.hpp"
#include "tracker/velocity_estimator.hpp"
#include "tracker/log_manager.hpp"

namespace tracker
{

class ByteTrackTracker : public ITracker
{
public:
    ByteTrackTracker(rclcpp::Node* node, LogManager* log_mgr);
    ~ByteTrackTracker() override = default;

    void init(double association_threshold,
              double max_track_age,
              int min_confirmed_frames,
              int velocity_window,
              double new_track_confidence_threshold,
              double duplicate_iou_threshold,
              int max_history_size,
              double operator_loss_timeout,
              double kalman_process_noise_std = 0.5,
              double kalman_measurement_noise_std = 0.3,
              double bbox_smoothing_alpha = 0.5,
              double world_gate_m = 8.0,
              bool debug_association = false);

    bool initialize(const TargetDetection& detection,
                    const sensor_msgs::msg::Image::ConstSharedPtr& image) override;

    bool update(const CameraFrame& frame) override;

    void reset() override;

    bool isTracking() const override;

    float confidence() const override;

    TargetState getTargetState() const override;

private:
    void initKalman(Track& track);
    void correctKalman(Track& track, const TargetDetection& detection);
    void predictTrack(Track& track, const rclcpp::Time& stamp);
    void updateMatchedTrack(Track& track, const TargetDetection& detection, const rclcpp::Time& stamp);
    float fuseConfidence(const Track& track, float detection_confidence) const;

    rclcpp::Node* node_;
    LogManager* log_mgr_;
    AssociationManager association_mgr_;
    VelocityEstimator velocity_estimator_;

    Track track_;
    bool is_tracking_{false};

    double max_track_age_{2.0};
    double operator_loss_timeout_{10.0};
    int min_confirmed_frames_{3};
    double new_track_confidence_threshold_{0.3};
    double duplicate_iou_threshold_{0.85};
    size_t max_history_size_{20U};
    uint32_t next_track_id_{1U};

    double kalman_process_noise_std_{0.5};
    double kalman_measurement_noise_std_{0.3};
    double bbox_smoothing_alpha_{0.5};
    double world_gate_m_{8.0};
    bool debug_association_{false};
};

} // namespace tracker
