#include "tracker/track_manager.hpp"
#include "tracker/bytetrack_tracker.hpp"
#include "tracker/ostrack_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>

namespace tracker
{

// =============================================================================
//  Construction / initialisation
// =============================================================================

TrackManager::TrackManager(rclcpp::Node* node, EventManager* event_mgr, LogManager* log_mgr)
: node_(node),
  event_mgr_(event_mgr),
  log_mgr_(log_mgr),
  association_mgr_(node),
  velocity_estimator_(node),
  tracker_(std::make_unique<ByteTrackTracker>(node, log_mgr)),
  last_seen_time_(0, 0, RCL_ROS_TIME)
{
}

void TrackManager::init(double association_threshold,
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

    // Initialise tracker interface
    std::string tracker_type = "ByteTrack";
    node_->get_parameter_or("tracker_type", tracker_type, tracker_type);

    if (tracker_type == "OSTrack") {
        tracker_ = std::make_unique<OSTrackTracker>(node_, log_mgr_);
        std::string model_path = "/home/adhithyan/tank_ai_ws/models/ostrack.onnx";
        node_->get_parameter_or("model_path", model_path, model_path);
        bool use_gpu = false;
        node_->get_parameter_or("use_gpu", use_gpu, use_gpu);
        double confidence_threshold = 0.35;
        node_->get_parameter_or("confidence_threshold", confidence_threshold, confidence_threshold);

        static_cast<OSTrackTracker*>(tracker_.get())->init(
            model_path, use_gpu, confidence_threshold, max_track_age, operator_loss_timeout,
            kalman_process_noise_std, kalman_measurement_noise_std, bbox_smoothing_alpha,
            world_gate_m, debug_association);
    } else {
        tracker_ = std::make_unique<ByteTrackTracker>(node_, log_mgr_);
        static_cast<ByteTrackTracker*>(tracker_.get())->init(
            association_threshold, max_track_age, min_confirmed_frames, velocity_window,
            new_track_confidence_threshold, duplicate_iou_threshold, max_history_size,
            operator_loss_timeout, kalman_process_noise_std, kalman_measurement_noise_std,
            bbox_smoothing_alpha, world_gate_m, debug_association);
    }
}

// =============================================================================
//  State Machine transitions
// =============================================================================

void TrackManager::updateState(uint32_t selected_target_id, const rclcpp::Time& stamp)
{
    if (selected_target_id == 0U) {
        if (state_ != TrackingState::IDLE) {
            tracker_->reset();
            state_ = TrackingState::IDLE;
            locked_target_id_ = 0U;
            std::cout << "[TRACK MANAGER] State Transition: -> IDLE\n";
        }
        return;
    }

    if (selected_target_id != locked_target_id_) {
        locked_target_id_ = selected_target_id;
        tracker_->reset();

        locked_class_name_ = "tank";
        locked_class_id_ = 0U;
        for (const auto& track : tracks_) {
            if (track.id == selected_target_id) {
                locked_class_name_ = track.class_name;
                locked_class_id_ = track.class_id;
                last_known_position_ = track.position;
                last_seen_time_ = stamp;
                break;
            }
        }
        state_ = TrackingState::ACQUIRE;
        std::cout << "[TRACK MANAGER] State Transition: -> ACQUIRE | Target: " << locked_target_id_ << "\n";
    }
}

bool TrackManager::findReacquisitionCandidate(const std::vector<messages::msg::Detection>& detections, TargetDetection& candidate) const
{
    double best_dist = 9999.0;
    int best_det_idx = -1;

    for (size_t i = 0; i < detections.size(); ++i) {
        const auto& det = detections[i];
        if (!det.has_position) continue;

        if (det.class_id != locked_class_id_ && det.class_name != locked_class_name_) continue;

        const double dx = det.position_3d.x - last_known_position_.x;
        const double dy = det.position_3d.y - last_known_position_.y;
        const double dz = det.position_3d.z - last_known_position_.z;
        const double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

        if (dist < 12.0 && dist < best_dist) {
            best_dist = dist;
            best_det_idx = static_cast<int>(i);
        }
    }

    if (best_det_idx >= 0) {
        const auto& det = detections[static_cast<size_t>(best_det_idx)];
        candidate.class_id = det.class_id;
        candidate.class_name = det.class_name;
        candidate.bbox.x = det.bbox_center_x;
        candidate.bbox.y = det.bbox_center_y;
        candidate.bbox.width = det.bbox_width;
        candidate.bbox.height = det.bbox_height;
        candidate.confidence = det.confidence;
        candidate.has_position = det.has_position;
        candidate.position_3d = det.position_3d;
        candidate.frame_id = det.frame_id;
        candidate.sensor_source = det.source_id;
        return true;
    }

    return false;
}

TargetState TrackManager::getLockedTargetState() const
{
    if (state_ == TrackingState::IDLE) {
        TargetState ts;
        ts.valid = false;
        return ts;
    }

    // Look up directly in tracks_ first for the most accurate current detection state
    if (locked_target_id_ > 0U) {
        for (const auto& track : tracks_) {
            if (track.id == locked_target_id_) {
                TargetState ts;
                ts.valid = (state_ != TrackingState::REACQUIRE);
                ts.track_id = track.id;
                // When actively visible, use latest detection bounding box
                if (track.consecutive_misses == 0) {
                    ts.bbox.x = track.bbox_center_x;
                    ts.bbox.y = track.bbox_center_y;
                    ts.bbox.width = track.bbox_width;
                    ts.bbox.height = track.bbox_height;
                } else {
                    ts.bbox.x = track.smooth_bbox_cx;
                    ts.bbox.y = track.smooth_bbox_cy;
                    ts.bbox.width = track.smooth_bbox_w;
                    ts.bbox.height = track.smooth_bbox_h;
                }
                ts.confidence = track.confidence;
                ts.timestamp = track.last_update_time;
                ts.position = track.position;
                ts.velocity = track.velocity;
                if (track.state == TrackState::TEMPORARILY_LOST || state_ == TrackingState::LOST) {
                    ts.track_state = 2U; // COASTING
                    ts.track_state_name = "COASTING";
                } else if (track.state == TrackState::CONFIRMED) {
                    ts.track_state = 1U; // CONFIRMED
                    ts.track_state_name = "CONFIRMED";
                } else {
                    ts.track_state = 0U; // TENTATIVE
                    ts.track_state_name = "TENTATIVE";
                }
                if (state_ == TrackingState::REACQUIRE) {
                    ts.valid = false;
                    ts.track_state = 3U; // LOST
                    ts.track_state_name = "LOST";
                }
                return ts;
            }
        }
    }

    TargetState ts = tracker_->getTargetState();
    ts.track_id = locked_target_id_;

    if (state_ == TrackingState::LOST) {
        ts.valid = true;
        ts.track_state = 2U; // COASTING
        ts.track_state_name = "COASTING";
    } else if (state_ == TrackingState::REACQUIRE) {
        ts.valid = false;
        ts.track_state = 3U; // LOST
        ts.track_state_name = "LOST";
    }
    return ts;
}

TrackingState TrackManager::getTrackingState() const
{
    return state_;
}

std::string TrackManager::getTrackingStateName() const
{
    switch (state_)
    {
        case TrackingState::IDLE: return "IDLE";
        case TrackingState::ACQUIRE: return "ACQUIRE";
        case TrackingState::TRACKING: return "TRACKING";
        case TrackingState::LOST: return "LOST";
        case TrackingState::REACQUIRE: return "REACQUIRE";
        default: return "UNKNOWN";
    }
}

// =============================================================================
//  Kalman helpers
// =============================================================================

void TrackManager::initKalman(Track& track)
{
    if (!track.has_position) return;
    track.kf.init(track.position.x, track.position.y, track.position.z,
                  kalman_process_noise_std_, kalman_measurement_noise_std_);
}

void TrackManager::correctKalman(Track& track, const messages::msg::Detection& detection)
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

// =============================================================================
//  predictAllTracks — called BEFORE association every frame
// =============================================================================

void TrackManager::predictAllTracks(const rclcpp::Time& stamp)
{
    for (auto& track : tracks_) {
        if (!track.kf.initialized()) continue;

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
}

// =============================================================================
//  Confidence fusion (exponential smoothing)
// =============================================================================

float TrackManager::fuseConfidence(const Track& track, float detection_confidence) const
{
    if (track.confidence_history.empty()) {
        return detection_confidence;
    }
    return (track.confidence_history.back() * 0.6F) + (detection_confidence * 0.4F);
}

// =============================================================================
//  Duplicate detection / track guard
// =============================================================================

bool TrackManager::isDuplicateDetection(const messages::msg::Detection& candidate,
                                        const std::vector<messages::msg::Detection>& accepted) const
{
    for (const auto& existing : accepted) {
        if (existing.class_id != candidate.class_id) continue;
        const float overlap = association_mgr_.computeIoU(
            existing.bbox_center_x, existing.bbox_center_y, existing.bbox_width, existing.bbox_height,
            candidate.bbox_center_x, candidate.bbox_center_y, candidate.bbox_width, candidate.bbox_height);
        if (overlap >= static_cast<float>(duplicate_iou_threshold_)) {
            return true;
        }
    }
    return false;
}

bool TrackManager::isDuplicateTrackCandidate(const messages::msg::Detection& detection) const
{
    for (const auto& track : tracks_) {
        if (track.class_id != detection.class_id) continue;

        const float tcx = (track.smooth_bbox_cx > 0.0F || track.smooth_bbox_cy > 0.0F)
                          ? track.smooth_bbox_cx : track.bbox_center_x;
        const float tcy = (track.smooth_bbox_cx > 0.0F || track.smooth_bbox_cy > 0.0F)
                          ? track.smooth_bbox_cy : track.bbox_center_y;
        const float tw  = (track.smooth_bbox_w  > 0.0F) ? track.smooth_bbox_w  : track.bbox_width;
        const float th  = (track.smooth_bbox_h  > 0.0F) ? track.smooth_bbox_h  : track.bbox_height;

        const float overlap = association_mgr_.computeIoU(
            tcx, tcy, tw, th,
            detection.bbox_center_x, detection.bbox_center_y,
            detection.bbox_width, detection.bbox_height);
        if (overlap >= static_cast<float>(duplicate_iou_threshold_)) {
            return true;
        }

        // Check 3D trajectory distance (against observed, predicted, and history)
        if (detection.has_position) {
            double min_d = 9999.0;
            if (track.has_position) {
                const double dx = track.position.x - detection.position_3d.x;
                const double dy = track.position.y - detection.position_3d.y;
                const double dz = track.position.z - detection.position_3d.z;
                min_d = std::min(min_d, std::sqrt(dx*dx + dy*dy + dz*dz));
            }
            if (track.kf.initialized()) {
                const double dx = track.kf.px() - detection.position_3d.x;
                const double dy = track.kf.py() - detection.position_3d.y;
                const double dz = track.kf.pz() - detection.position_3d.z;
                min_d = std::min(min_d, std::sqrt(dx*dx + dy*dy + dz*dz));
            }
            for (const auto& hp : track.position_history) {
                const double dx = hp.x - detection.position_3d.x;
                const double dy = hp.y - detection.position_3d.y;
                const double dz = hp.z - detection.position_3d.z;
                min_d = std::min(min_d, std::sqrt(dx*dx + dy*dy + dz*dz));
            }

            double limit = (track.state == TrackState::TEMPORARILY_LOST) ? 6.0 : 3.5;
            if (track.kf.initialized()) {
                const double max_sigma = std::max({track.kf.sigma_x(), track.kf.sigma_y(), track.kf.sigma_z()});
                limit = std::max(limit, 2.5 * max_sigma);
            }
            if (min_d < limit) {
                return true;
            }
        }
    }
    return false;
}

// =============================================================================
//  updateMatchedTrack
// =============================================================================

void TrackManager::updateMatchedTrack(Track& track,
                                      const messages::msg::Detection& detection,
                                      const rclcpp::Time& stamp)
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

    const bool was_confirmed = track.confirmed;

    track.class_id    = detection.class_id;
    track.class_name  = detection.class_name;
    track.confidence  = fuseConfidence(track, detection.confidence);
    track.frame_id    = detection.frame_id;
    track.sensor_source = detection.source_id;
    track.total_updates += 1U;
    track.consecutive_hits  += 1U;
    track.consecutive_misses = 0U;
    track.last_detection_time = stamp;

    track.bbox_center_x = detection.bbox_center_x;
    track.bbox_center_y = detection.bbox_center_y;
    track.bbox_width    = detection.bbox_width;
    track.bbox_height   = detection.bbox_height;

    const float alpha = static_cast<float>(bbox_smoothing_alpha_);
    if (track.smooth_bbox_cx == 0.0F && track.smooth_bbox_cy == 0.0F) {
        track.smooth_bbox_cx = detection.bbox_center_x;
        track.smooth_bbox_cy = detection.bbox_center_y;
        track.smooth_bbox_w  = detection.bbox_width;
        track.smooth_bbox_h  = detection.bbox_height;
    } else {
        track.smooth_bbox_cx = alpha * detection.bbox_center_x + (1.0F - alpha) * track.smooth_bbox_cx;
        track.smooth_bbox_cy = alpha * detection.bbox_center_y + (1.0F - alpha) * track.smooth_bbox_cy;
        track.smooth_bbox_w  = alpha * detection.bbox_width    + (1.0F - alpha) * track.smooth_bbox_w;
        track.smooth_bbox_h  = alpha * detection.bbox_height   + (1.0F - alpha) * track.smooth_bbox_h;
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

    bool was_lost = (track.state == TrackState::TEMPORARILY_LOST);
    if (!track.confirmed && static_cast<int>(track.consecutive_hits) >= min_confirmed_frames_) {
        track.confirmed = true;
        track.state = TrackState::CONFIRMED;
    } else if (track.state == TrackState::TEMPORARILY_LOST) {
        track.state = track.confirmed ? TrackState::CONFIRMED : TrackState::TENTATIVE;
    } else if (track.state == TrackState::TENTATIVE && track.confirmed) {
        track.state = TrackState::CONFIRMED;
    }

    if (was_lost) {
        std::string log_msg = "[TRACKER] Tracker State: ACTIVE | Track ID: " + std::to_string(track.id) + " (Reacquired target)";
        std::cout << log_msg << std::endl;
        log_mgr_->logInfo(log_msg);
    }

    track.last_update_time = stamp;

    if (!was_confirmed && track.confirmed) {
        log_mgr_->logInfo("Track " + std::to_string(track.id) + " confirmed");
        std::cout << "[TRACKER] Tracker State: ACTIVE | Track ID: " << track.id << " (Confirmed first time)\n";
    }
}

// =============================================================================
//  createTrack
// =============================================================================

void TrackManager::createTrack(const messages::msg::Detection& detection, const rclcpp::Time& stamp)
{
    Track track;
    track.id         = next_track_id_++;
    track.class_id   = detection.class_id;
    track.class_name = detection.class_name;
    track.position   = detection.position_3d;
    track.confidence = detection.confidence;

    track.bbox_center_x = detection.bbox_center_x;
    track.bbox_center_y = detection.bbox_center_y;
    track.bbox_width    = detection.bbox_width;
    track.bbox_height   = detection.bbox_height;

    track.smooth_bbox_cx = detection.bbox_center_x;
    track.smooth_bbox_cy = detection.bbox_center_y;
    track.smooth_bbox_w  = detection.bbox_width;
    track.smooth_bbox_h  = detection.bbox_height;

    track.has_position = detection.has_position;
    track.confirmed    = (min_confirmed_frames_ <= 1);
    track.total_updates    = 1U;
    track.consecutive_hits = 1U;
    track.consecutive_misses = 0U;
    track.start_time        = stamp;
    track.last_update_time  = stamp;
    track.last_detection_time = stamp;
    track.frame_id       = detection.frame_id;
    track.sensor_source  = detection.source_id;
    track.state = track.confirmed ? TrackState::CONFIRMED : TrackState::TENTATIVE;

    if (detection.has_position) {
        track.position_history.push_back(detection.position_3d);
        track.time_history.push_back(stamp);
        track.kf.init(detection.position_3d.x,
                      detection.position_3d.y,
                      detection.position_3d.z,
                      kalman_process_noise_std_,
                      kalman_measurement_noise_std_);
    }
    track.confidence_history.push_back(detection.confidence);

    tracks_.push_back(std::move(track));

    std::cout << "[TRACKER] Created Track " << tracks_.back().id
              << " class=" << tracks_.back().class_name
              << " pos=[" << detection.position_3d.x << ", "
              << detection.position_3d.y << ", " << detection.position_3d.z << "]\n";

    event_mgr_->publishEvent(1U, tracks_.back().id, "Track created: " + tracks_.back().class_name);
}

// =============================================================================
//  pruneLostTracks
// =============================================================================

void TrackManager::pruneLostTracks(const rclcpp::Time& stamp, uint32_t selected_target_id)
{
    for (auto it = tracks_.begin(); it != tracks_.end(); ) {
        const double elapsed = (stamp - it->last_detection_time).seconds();
        const double timeout = (selected_target_id > 0U && it->id == selected_target_id)
                               ? operator_loss_timeout_
                               : max_track_age_;
        if (elapsed > timeout) {
            it->state = TrackState::DELETED;

            std::string log_msg = "[TRACKER] Tracker State: LOST | Track ID: " + std::to_string(it->id) + " (Deleted after timeout - elapsed=" + std::to_string(elapsed) + "s, timeout=" + std::to_string(timeout) + "s)";
            std::cout << log_msg << std::endl;
            log_mgr_->logInfo(log_msg);

            event_mgr_->publishEvent(3U, it->id, "Track removed after timeout: " + it->class_name);
            it = tracks_.erase(it);
        } else {
            ++it;
        }
    }
}

// =============================================================================
//  update — main entry point called every detection frame
// =============================================================================

void TrackManager::update(const std::vector<messages::msg::Detection>& detections,
                          const rclcpp::Time& stamp,
                          uint32_t selected_target_id,
                          const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                          const sensor_msgs::msg::Image::ConstSharedPtr& image)
{
    // Deduplicate detections
    std::vector<messages::msg::Detection> filtered_detections;
    filtered_detections.reserve(detections.size());
    for (const auto& detection : detections) {
        if (!isDuplicateDetection(detection, filtered_detections)) {
            filtered_detections.push_back(detection);
        }
    }

    // Assign global IDs
    std::vector<uint32_t> detection_ids;
    detection_ids.reserve(filtered_detections.size());
    for (size_t i = 0; i < filtered_detections.size(); ++i) {
        detection_ids.push_back(global_detection_counter_++);
    }

    // 1. Manage state machine transitions
    updateState(selected_target_id, stamp);

    // 2. Predict and associate tracks database (Hungarian + 3D fallback + create tracks)
    predictAllTracks(stamp);

    std::vector<std::pair<size_t, size_t>> matches;
    std::vector<size_t> unmatched_tracks;
    std::vector<size_t> unmatched_detections;
    matches.reserve(std::min(tracks_.size(), filtered_detections.size()));

    association_mgr_.associate(tracks_, filtered_detections, matches,
                               unmatched_tracks, unmatched_detections,
                               selected_target_id, tf_buffer, stamp);

    for (const auto& [track_index, detection_index] : matches) {
        auto& track = tracks_[track_index];
        const auto& detection = filtered_detections[detection_index];
        const uint32_t det_id = detection_ids[detection_index];
        updateMatchedTrack(track, detection, stamp);
        track.last_matched_detection_id = det_id;
    }

    // Fallback 3-D association
    {
        std::vector<size_t> remaining_unmatched_dets;
        for (const size_t det_idx : unmatched_detections) {
            const auto& detection = filtered_detections[det_idx];
            if (!detection.has_position) {
                remaining_unmatched_dets.push_back(det_idx);
                continue;
            }

            double best_dist = 9999.0;
            int    best_track = -1;

            for (const size_t track_idx : unmatched_tracks) {
                const auto& track = tracks_[track_idx];
                if (track.class_id != detection.class_id &&
                    track.class_name != detection.class_name) continue;

                const double kx = track.kf.initialized() ? track.kf.px() : track.position.x;
                const double ky = track.kf.initialized() ? track.kf.py() : track.position.y;
                const double kz = track.kf.initialized() ? track.kf.pz() : track.position.z;

                if (!track.has_position && !track.kf.initialized()) continue;

                const double dx   = kx - detection.position_3d.x;
                const double dy   = ky - detection.position_3d.y;
                const double dz   = kz - detection.position_3d.z;
                const double dist = std::sqrt(dx*dx + dy*dy + dz*dz);

                double limit = (selected_target_id > 0U && track.id == selected_target_id) ? 12.0 : 6.0;
                if (track.kf.initialized()) {
                    const double max_sigma = std::max({track.kf.sigma_x(), track.kf.sigma_y(), track.kf.sigma_z()});
                    limit = std::max(limit, 3.0 * max_sigma);
                }

                if (dist < limit && dist < best_dist) {
                    best_dist  = dist;
                    best_track = static_cast<int>(track_idx);
                }
            }

            if (best_track >= 0) {
                auto& track = tracks_[static_cast<size_t>(best_track)];
                const uint32_t det_id = detection_ids[det_idx];
                updateMatchedTrack(track, detection, stamp);
                track.last_matched_detection_id = det_id;
                unmatched_tracks.erase(
                    std::remove(unmatched_tracks.begin(), unmatched_tracks.end(),
                                static_cast<size_t>(best_track)),
                    unmatched_tracks.end());
            } else {
                remaining_unmatched_dets.push_back(det_idx);
            }
        }
        unmatched_detections = std::move(remaining_unmatched_dets);
    }

    for (const size_t track_index : unmatched_tracks) {
        auto& track = tracks_[track_index];
        track.consecutive_hits  = 0U;
        track.consecutive_misses += 1U;
        track.state = TrackState::TEMPORARILY_LOST;
    }

    for (const size_t detection_index : unmatched_detections) {
        const auto& detection = filtered_detections[detection_index];
        if (detection.confidence < static_cast<float>(new_track_confidence_threshold_)) continue;
        if (isDuplicateTrackCandidate(detection)) continue;
        createTrack(detection, stamp);
    }

    pruneLostTracks(stamp, selected_target_id);

    // 3. Execute modular tracker updates based on tracking state machine
    CameraFrame frame;
    frame.image = image;
    frame.timestamp = stamp;
    frame.tf_buffer = tf_buffer;
    frame.detections.reserve(filtered_detections.size());
    for (const auto& det : filtered_detections) {
        TargetDetection td;
        td.class_id = det.class_id;
        td.class_name = det.class_name;
        td.bbox.x = det.bbox_center_x;
        td.bbox.y = det.bbox_center_y;
        td.bbox.width = det.bbox_width;
        td.bbox.height = det.bbox_height;
        td.confidence = det.confidence;
        td.has_position = det.has_position;
        td.position_3d = det.position_3d;
        td.frame_id = det.frame_id;
        td.sensor_source = det.source_id;
        frame.detections.push_back(td);
    }

    if (state_ == TrackingState::ACQUIRE) {
        bool found = false;
        size_t matched_det_idx = 0;
        for (const auto& [track_index, detection_index] : matches) {
            if (tracks_[track_index].id == locked_target_id_) {
                matched_det_idx = detection_index;
                found = true;
                break;
            }
        }
        if (found) {
            TargetDetection matched_det;
            const auto& det = filtered_detections[matched_det_idx];
            matched_det.class_id = det.class_id;
            matched_det.class_name = det.class_name;
            matched_det.bbox.x = det.bbox_center_x;
            matched_det.bbox.y = det.bbox_center_y;
            matched_det.bbox.width = det.bbox_width;
            matched_det.bbox.height = det.bbox_height;
            matched_det.confidence = det.confidence;
            matched_det.has_position = det.has_position;
            matched_det.position_3d = det.position_3d;
            matched_det.frame_id = det.frame_id;
            matched_det.sensor_source = det.source_id;

            tracker_->initialize(matched_det, image);
            state_ = TrackingState::TRACKING;
            last_seen_time_ = stamp;
            last_known_position_ = matched_det.position_3d;
            std::cout << "[TRACK MANAGER] State Transition: ACQUIRE -> TRACKING | Tracked locked target " << locked_target_id_ << "\n";
        }
    } else if (state_ == TrackingState::TRACKING) {
        bool tracking_ok = tracker_->update(frame);
        if (tracking_ok) {
            TargetState ts = tracker_->getTargetState();
            last_seen_time_ = ts.timestamp;
            last_known_position_ = ts.position;
        } else {
            state_ = TrackingState::LOST;
            std::cout << "[TRACK MANAGER] State Transition: TRACKING -> LOST | Target lost\n";
        }
    } else if (state_ == TrackingState::LOST) {
        bool tracking_ok = tracker_->update(frame);
        if (tracking_ok) {
            TargetState ts = tracker_->getTargetState();
            if (ts.track_state == 1U) { // CONFIRMED
                state_ = TrackingState::TRACKING;
                last_seen_time_ = ts.timestamp;
                last_known_position_ = ts.position;
                std::cout << "[TRACK MANAGER] State Transition: LOST -> TRACKING | Target reacquired by tracker\n";
            }
        } else {
            state_ = TrackingState::REACQUIRE;
            std::cout << "[TRACK MANAGER] State Transition: LOST -> REACQUIRE | Triggering re-acquisition\n";
        }
    } else if (state_ == TrackingState::REACQUIRE) {
        TargetDetection candidate;
        if (findReacquisitionCandidate(filtered_detections, candidate)) {
            tracker_->initialize(candidate, image);
            state_ = TrackingState::TRACKING;
            last_seen_time_ = stamp;
            last_known_position_ = candidate.position_3d;
            std::cout << "[TRACK MANAGER] State Transition: REACQUIRE -> TRACKING | Target reacquired!\n";
        }
    }
}

const std::vector<Track>& TrackManager::getTracks() const
{
    return tracks_;
}

}  // namespace tracker
