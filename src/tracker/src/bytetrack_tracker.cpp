#include "tracker/bytetrack_tracker.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace tracker
{

ByteTrackTracker::ByteTrackTracker(rclcpp::Node* node, LogManager* log_mgr)
: node_(node),
  log_mgr_(log_mgr),
  association_mgr_(node),
  velocity_estimator_(node)
{
}

void ByteTrackTracker::init(double association_threshold,
                            double max_track_age,
                            int    min_confirmed_frames,
                            int    velocity_window,
                            double new_track_confidence_threshold,
                            double duplicate_iou_threshold,
                            int    max_history_size,
                            double operator_loss_timeout,
                            double kalman_process_noise_std,
                            double kalman_measurement_noise_std,
                            double bbox_smoothing_alpha,
                            double world_gate_m,
                            bool   debug_association)
{
    max_track_age_                  = max_track_age;
    operator_loss_timeout_          = operator_loss_timeout;
    min_confirmed_frames_           = std::max(1, min_confirmed_frames);
    new_track_confidence_threshold_ = new_track_confidence_threshold;
    duplicate_iou_threshold_        = duplicate_iou_threshold;
    max_history_size_               = static_cast<size_t>(std::max(2, max_history_size));
    kalman_process_noise_std_       = kalman_process_noise_std;
    kalman_measurement_noise_std_   = kalman_measurement_noise_std;
    bbox_smoothing_alpha_           = std::max(0.0, std::min(1.0, bbox_smoothing_alpha));
    world_gate_m_                   = world_gate_m;
    debug_association_              = debug_association;

    association_mgr_.init(association_threshold, world_gate_m, debug_association);
    velocity_estimator_.init(velocity_window);
}

void ByteTrackTracker::initKalman(Track& track)
{
    if (!track.has_position) return;
    track.kf.init(track.position.x, track.position.y, track.position.z,
                  kalman_process_noise_std_, kalman_measurement_noise_std_);
}

void ByteTrackTracker::correctKalman(Track& track, const TargetDetection& detection)
{
    if (!detection.has_position) return;

    if (!track.kf.initialized()) {
        track.kf.init(detection.position_3d.x,
                      detection.position_3d.y,
                      detection.position_3d.z,
                      kalman_process_noise_std_,
                      kalman_measurement_noise_std_);
        return;
    }

    track.kf.correct(detection.position_3d.x,
                     detection.position_3d.y,
                     detection.position_3d.z,
                     detection.confidence);

    track.position.x = track.kf.px();
    track.position.y = track.kf.py();
    track.position.z = track.kf.pz();
}

void ByteTrackTracker::predictTrack(Track& track, const rclcpp::Time& stamp)
{
    if (!track.kf.initialized()) return;

    const double dt = (stamp - track.last_update_time).seconds();
    if (dt > 1.0e-6 && dt < 10.0) {
        track.kf.predict(dt);

        track.predicted_position.x = track.kf.px();
        track.predicted_position.y = track.kf.py();
        track.predicted_position.z = track.kf.pz();

        if (track.has_position) {
            track.position.x = track.kf.px();
            track.position.y = track.kf.py();
            track.position.z = track.kf.pz();
        }

        track.last_update_time = stamp;
    }
}

float ByteTrackTracker::fuseConfidence(const Track& track, float detection_confidence) const
{
    if (track.confidence_history.empty()) {
        return detection_confidence;
    }
    return (track.confidence_history.back() * 0.6F) + (detection_confidence * 0.4F);
}

void ByteTrackTracker::updateMatchedTrack(Track& track, const TargetDetection& detection, const rclcpp::Time& stamp)
{
    if (detection.has_position) {
        correctKalman(track, detection);
        track.has_position = true;
    } else {
        if (track.kf.initialized()) {
            track.position.x = track.kf.px();
            track.position.y = track.kf.py();
            track.position.z = track.kf.pz();
        }
    }

    geometry_msgs::msg::Vector3 fallback_velocity;
    if (!track.position_history.empty() && !track.time_history.empty() && detection.has_position) {
        const double dt = (stamp - track.time_history.back()).seconds();
        if (dt > 1.0e-6) {
            fallback_velocity.x = (detection.position_3d.x - track.position_history.back().x) / dt;
            fallback_velocity.y = (detection.position_3d.y - track.position_history.back().y) / dt;
            fallback_velocity.z = (detection.position_3d.z - track.position_history.back().z) / dt;
        }
    }

    track.class_id    = detection.class_id;
    track.class_name  = detection.class_name;
    track.confidence  = fuseConfidence(track, detection.confidence);
    track.frame_id    = detection.frame_id;
    track.sensor_source = detection.sensor_source;
    track.total_updates += 1U;
    track.consecutive_hits  += 1U;
    track.consecutive_misses = 0U;
    track.last_detection_time = stamp;

    track.bbox_center_x = detection.bbox.x;
    track.bbox_center_y = detection.bbox.y;
    track.bbox_width    = detection.bbox.width;
    track.bbox_height   = detection.bbox.height;

    const float alpha = static_cast<float>(bbox_smoothing_alpha_);
    if (track.smooth_bbox_cx == 0.0F && track.smooth_bbox_cy == 0.0F) {
        track.smooth_bbox_cx = detection.bbox.x;
        track.smooth_bbox_cy = detection.bbox.y;
        track.smooth_bbox_w  = detection.bbox.width;
        track.smooth_bbox_h  = detection.bbox.height;
    } else {
        track.smooth_bbox_cx = alpha * detection.bbox.x + (1.0F - alpha) * track.smooth_bbox_cx;
        track.smooth_bbox_cy = alpha * detection.bbox.y + (1.0F - alpha) * track.smooth_bbox_cy;
        track.smooth_bbox_w  = alpha * detection.bbox.width    + (1.0F - alpha) * track.smooth_bbox_w;
        track.smooth_bbox_h  = alpha * detection.bbox.height   + (1.0F - alpha) * track.smooth_bbox_h;
    }

    if (detection.has_position) {
        track.position_history.push_back(detection.position_3d);
        track.time_history.push_back(stamp);
        while (track.position_history.size() > max_history_size_) track.position_history.pop_front();
        while (track.time_history.size()     > max_history_size_) track.time_history.pop_front();

        geometry_msgs::msg::Vector3 kf_vel;
        kf_vel.x = track.kf.vx();
        kf_vel.y = track.kf.vy();
        kf_vel.z = track.kf.vz();

        track.velocity = (track.kf.initialized()) ? kf_vel :
            velocity_estimator_.estimateVelocity(track.position_history, track.time_history, fallback_velocity);
    }

    track.confidence_history.push_back(track.confidence);
    while (track.confidence_history.size() > max_history_size_) track.confidence_history.pop_front();

    track.state = TrackState::CONFIRMED;
    track.last_update_time = stamp;
}

bool ByteTrackTracker::initialize(const TargetDetection& detection,
                                  const sensor_msgs::msg::Image::ConstSharedPtr& image)
{
    (void)image;
    track_ = Track();
    track_.id         = next_track_id_++;
    track_.class_id   = detection.class_id;
    track_.class_name = detection.class_name;
    track_.position   = detection.position_3d;
    track_.confidence = detection.confidence;

    track_.bbox_center_x = detection.bbox.x;
    track_.bbox_center_y = detection.bbox.y;
    track_.bbox_width    = detection.bbox.width;
    track_.bbox_height   = detection.bbox.height;

    track_.smooth_bbox_cx = detection.bbox.x;
    track_.smooth_bbox_cy = detection.bbox.y;
    track_.smooth_bbox_w  = detection.bbox.width;
    track_.smooth_bbox_h  = detection.bbox.height;

    track_.has_position = detection.has_position;
    track_.confirmed    = true;
    track_.total_updates    = 1U;
    track_.consecutive_hits = 1U;
    track_.consecutive_misses = 0U;
    track_.start_time        = node_->now();
    track_.last_update_time  = node_->now();
    track_.last_detection_time = node_->now();
    track_.frame_id       = detection.frame_id;
    track_.sensor_source  = detection.sensor_source;
    track_.state = TrackState::CONFIRMED;

    if (detection.has_position) {
        track_.position_history.push_back(detection.position_3d);
        track_.time_history.push_back(node_->now());
        track_.kf.init(detection.position_3d.x,
                      detection.position_3d.y,
                      detection.position_3d.z,
                      kalman_process_noise_std_,
                      kalman_measurement_noise_std_);
    }
    track_.confidence_history.push_back(detection.confidence);

    is_tracking_ = true;
    return true;
}

bool ByteTrackTracker::update(const CameraFrame& frame)
{
    if (!is_tracking_) return false;

    predictTrack(track_, frame.timestamp);

    std::vector<messages::msg::Detection> det_msgs;
    det_msgs.reserve(frame.detections.size());
    for (const auto& det : frame.detections) {
        messages::msg::Detection d;
        d.class_id = det.class_id;
        d.class_name = det.class_name;
        d.confidence = det.confidence;
        d.bbox_center_x = det.bbox.x;
        d.bbox_center_y = det.bbox.y;
        d.bbox_width = det.bbox.width;
        d.bbox_height = det.bbox.height;
        d.position_3d = det.position_3d;
        d.has_position = det.has_position;
        d.frame_id = det.frame_id;
        d.source_id = det.sensor_source;
        det_msgs.push_back(d);
    }

    std::vector<Track> tracks = { track_ };
    std::vector<std::pair<size_t, size_t>> matches;
    std::vector<size_t> unmatched_tracks;
    std::vector<size_t> unmatched_detections;
    association_mgr_.associate(tracks, det_msgs, matches,
                               unmatched_tracks, unmatched_detections,
                               track_.id, frame.tf_buffer, frame.timestamp);

    bool matched = false;
    size_t matched_det_idx = 0;

    if (!matches.empty()) {
        matched = true;
        matched_det_idx = matches[0].second;
    } else {
        double best_dist = 9999.0;
        int best_det_idx = -1;

        if (track_.kf.initialized() || track_.has_position) {
            for (size_t det_idx : unmatched_detections) {
                const auto& detection = frame.detections[det_idx];
                if (!detection.has_position) continue;

                if (track_.class_id != detection.class_id &&
                    track_.class_name != detection.class_name) continue;

                const double kx = track_.kf.initialized() ? track_.kf.px() : track_.position.x;
                const double ky = track_.kf.initialized() ? track_.kf.py() : track_.position.y;
                const double kz = track_.kf.initialized() ? track_.kf.pz() : track_.position.z;

                const double dx = kx - detection.position_3d.x;
                const double dy = ky - detection.position_3d.y;
                const double dz = kz - detection.position_3d.z;
                const double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

                double limit = 12.0; 
                if (track_.kf.initialized()) {
                    const double max_sigma = std::max({track_.kf.sigma_x(), track_.kf.sigma_y(), track_.kf.sigma_z()});
                    limit = std::max(limit, 3.0 * max_sigma);
                }

                if (dist < limit && dist < best_dist) {
                    best_dist = dist;
                    best_det_idx = static_cast<int>(det_idx);
                }
            }
        }

        if (best_det_idx >= 0) {
            matched = true;
            matched_det_idx = static_cast<size_t>(best_det_idx);
            std::cout << "[TRACKER] Fallback 3D match: Det on locked track " << track_.id
                      << " (dist=" << std::fixed << std::setprecision(2) << best_dist << "m)\n";
        }
    }

    if (matched) {
        updateMatchedTrack(track_, frame.detections[matched_det_idx], frame.timestamp);
        track_.last_matched_detection_id = 9999U; 
    } else {
        track_.consecutive_hits = 0U;
        track_.consecutive_misses += 1U;
        track_.state = TrackState::TEMPORARILY_LOST;

        const double elapsed = (frame.timestamp - track_.last_detection_time).seconds();
        const double timeout = operator_loss_timeout_; 
        if (elapsed > timeout) {
            track_.state = TrackState::DELETED;
            is_tracking_ = false;
            std::cout << "[TRACKER] Tracker State: LOST | Track ID: " << track_.id
                      << " (Deleted after timeout - elapsed=" << elapsed << "s)\n";
        }
    }

    return is_tracking_;
}

void ByteTrackTracker::reset()
{
    is_tracking_ = false;
    track_ = Track();
}

bool ByteTrackTracker::isTracking() const
{
    return is_tracking_;
}

float ByteTrackTracker::confidence() const
{
    return track_.confidence;
}

TargetState ByteTrackTracker::getTargetState() const
{
    TargetState state;
    state.valid = is_tracking_;
    state.track_id = track_.id;
    state.bbox.x = track_.smooth_bbox_cx;
    state.bbox.y = track_.smooth_bbox_cy;
    state.bbox.width = track_.smooth_bbox_w;
    state.bbox.height = track_.smooth_bbox_h;
    state.confidence = track_.confidence;
    state.timestamp = track_.last_update_time;
    state.position = track_.position;
    state.velocity = track_.velocity;
    if (track_.state == TrackState::TEMPORARILY_LOST) {
        state.track_state = 2U; // COASTING
        state.track_state_name = "COASTING";
    } else if (track_.state == TrackState::CONFIRMED) {
        state.track_state = 1U; // CONFIRMED
        state.track_state_name = "CONFIRMED";
    } else {
        state.track_state = 0U; // TENTATIVE
        state.track_state_name = "TENTATIVE";
    }
    return state;
}

} // namespace tracker
