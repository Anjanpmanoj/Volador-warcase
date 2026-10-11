#include "tracker/association_manager.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <tuple>

namespace tracker
{

// =============================================================================
//  Construction / initialisation
// =============================================================================

AssociationManager::AssociationManager(rclcpp::Node* node)
: node_(node)
{
}

void AssociationManager::init(double association_threshold,
                               double world_gate_m,
                               bool   debug_output)
{
    association_threshold_ = association_threshold;
    world_gate_m_           = world_gate_m;
    debug_output_           = debug_output;
}

// =============================================================================
//  IoU helper (normalised coordinates)
// =============================================================================

float AssociationManager::computeIoU(float cx1, float cy1, float w1, float h1,
                                     float cx2, float cy2, float w2, float h2) const
{
    const float min_x1 = cx1 - (w1 * 0.5F);
    const float max_x1 = cx1 + (w1 * 0.5F);
    const float min_y1 = cy1 - (h1 * 0.5F);
    const float max_y1 = cy1 + (h1 * 0.5F);
    const float min_x2 = cx2 - (w2 * 0.5F);
    const float max_x2 = cx2 + (w2 * 0.5F);
    const float min_y2 = cy2 - (h2 * 0.5F);
    const float max_y2 = cy2 + (h2 * 0.5F);

    const float inter_w = std::max(0.0F, std::min(max_x1, max_x2) - std::max(min_x1, min_x2));
    const float inter_h = std::max(0.0F, std::min(max_y1, max_y2) - std::max(min_y1, min_y2));
    const float inter_area = inter_w * inter_h;
    const float union_area = (w1 * h1) + (w2 * h2) - inter_area;
    return union_area > 0.0F ? (inter_area / union_area) : 0.0F;
}

// =============================================================================
//  World→image projection (ego-motion compensated)
// =============================================================================

bool AssociationManager::projectWorldToImage(const geometry_msgs::msg::Point& world_pos,
                                             float& img_x, float& img_y,
                                             const geometry_msgs::msg::TransformStamped& transform) const
{
    const double tx = transform.transform.translation.x;
    const double ty = transform.transform.translation.y;
    const double tz = transform.transform.translation.z;
    const double qx = transform.transform.rotation.x;
    const double qy = transform.transform.rotation.y;
    const double qz = transform.transform.rotation.z;
    const double qw = transform.transform.rotation.w;

    // Rotation matrix from quaternion
    const double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double r01 = 2.0 * (qx * qy - qz * qw);
    const double r02 = 2.0 * (qx * qz + qy * qw);
    const double r10 = 2.0 * (qx * qy + qz * qw);
    const double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    const double r12 = 2.0 * (qy * qz - qx * qw);
    const double r20 = 2.0 * (qx * qz - qy * qw);
    const double r21 = 2.0 * (qy * qz + qx * qw);
    const double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);

    // p_cam = R * p_world + T
    const double cx_c = r00 * world_pos.x + r01 * world_pos.y + r02 * world_pos.z + tx;
    const double cy_c = r10 * world_pos.x + r11 * world_pos.y + r12 * world_pos.z + ty;
    const double cz_c = r20 * world_pos.x + r21 * world_pos.y + r22 * world_pos.z + tz;

    if (cz_c <= 0.1) return false;

    // Camera intrinsics (matching simulation camera parameters)
    double FX = 270.0, FY = 270.0, CX = 320.0, CY = 240.0;
    if (node_) {
        node_->get_parameter("camera.fx", FX);
        node_->get_parameter("camera.fy", FY);
        node_->get_parameter("camera.cx", CX);
        node_->get_parameter("camera.cy", CY);
    }
    constexpr double IMG_W = 640.0, IMG_H = 480.0;

    img_x = static_cast<float>((FX * (cx_c / cz_c) + CX) / IMG_W);
    img_y = static_cast<float>((FY * (cy_c / cz_c) + CY) / IMG_H);
    return true;
}

// =============================================================================
//  Per-pair combined cost  (returns value in [0, 1], 0 = perfect, 1 = no match)
// =============================================================================

float AssociationManager::computeCost(const Track& track,
                                      const messages::msg::Detection& detection,
                                      uint32_t selected_target_id,
                                      const geometry_msgs::msg::TransformStamped& transform,
                                      bool has_transform) const
{
    // =========================================================================
    // Association principle:
    //
    // 1. For temporarily lost tracks, LAST OBSERVED WORLD POSITION is the
    //    primary identity anchor.
    // 2. Kalman prediction is supporting evidence, not the identity source.
    // 3. Image-space geometry is secondary because UAV motion can cause large
    //    pixel displacement during takeoff/climb.
    // 4. For moving targets, recent observed position history remains useful;
    //    the existing KF is only used as supporting information.
    // =========================================================================

    const bool lost_track = (track.state == TrackState::TEMPORARILY_LOST);

    // -------------------------------------------------------------------------
    // World-space distance (trajectory-aware: stationary & moving targets)
    // -------------------------------------------------------------------------
    float score_3d = 0.0F;
    bool have_3d = false;

    double base_gate = world_gate_m_;
    if (selected_target_id > 0U && track.id == selected_target_id) {
        base_gate = std::max(world_gate_m_ * 2.5, 10.0);
    }
    if (lost_track) {
        base_gate = std::max(world_gate_m_ * 2.5, 12.0);
    }
    if (track.kf.initialized()) {
        const double max_sigma = std::max({track.kf.sigma_x(), track.kf.sigma_y(), track.kf.sigma_z()});
        base_gate = std::max(base_gate, 3.0 * max_sigma);
    }

    double best_dist_3d = 1.0e9;

    if (detection.has_position) {
        // 1. Distance to last observed position
        if (track.has_position) {
            const double dx = track.position.x - detection.position_3d.x;
            const double dy = track.position.y - detection.position_3d.y;
            const double dz = track.position.z - detection.position_3d.z;
            const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d < best_dist_3d) best_dist_3d = d;
            have_3d = true;
        }

        // 2. Distance to KF prediction / trajectory extrapolation (for moving targets)
        if (track.kf.initialized()) {
            const double dx = track.kf.px() - detection.position_3d.x;
            const double dy = track.kf.py() - detection.position_3d.y;
            const double dz = track.kf.pz() - detection.position_3d.z;
            const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d < best_dist_3d) best_dist_3d = d;
            have_3d = true;
        }

        // 3. Distance to recent position history (trajectory signal)
        for (const auto& hist_pos : track.position_history) {
            const double dx = hist_pos.x - detection.position_3d.x;
            const double dy = hist_pos.y - detection.position_3d.y;
            const double dz = hist_pos.z - detection.position_3d.z;
            const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d < best_dist_3d) best_dist_3d = d;
            have_3d = true;
        }

        if (have_3d) {
            // Physical distance score with smooth exponential decay
            score_3d = static_cast<float>(std::exp(-best_dist_3d / 3.5));

            // KF covariance supporting evidence
            if (track.kf.initialized()) {
                const double sx = std::max(1.5, track.kf.sigma_x());
                const double sy = std::max(1.5, track.kf.sigma_y());
                const double sz = std::max(1.5, track.kf.sigma_z());
                const double dx = track.kf.px() - detection.position_3d.x;
                const double dy = track.kf.py() - detection.position_3d.y;
                const double dz = track.kf.pz() - detection.position_3d.z;
                const double d_norm = std::sqrt(dx * dx / (sx * sx) + dy * dy / (sy * sy) + dz * dz / (sz * sz));
                float score_cov = static_cast<float>(std::exp(-d_norm / 1.5));
                score_3d = std::max(score_3d, score_cov);
            }
        }
    }

    // -------------------------------------------------------------------------
    // -------------------------------------------------------------------------
    // Ego-motion-compensated image position
    // -------------------------------------------------------------------------
    float proj_x = 0.0F;
    float proj_y = 0.0F;
    bool have_proj = false;

    if (has_transform) {
        geometry_msgs::msg::Point reference_position;
        if (track.kf.initialized()) {
            reference_position.x = track.kf.px();
            reference_position.y = track.kf.py();
            reference_position.z = track.kf.pz();
            have_proj = projectWorldToImage(
                reference_position, proj_x, proj_y, transform);
        } else if (track.has_position) {
            reference_position = track.position;
            have_proj = projectWorldToImage(
                reference_position, proj_x, proj_y, transform);
        }
    }

    // Gating check: only reject if both 3D trajectory distance and projected 2D distance fail
    if (have_3d && best_dist_3d > base_gate) {
        if (have_proj) {
            const float proj_dist_2d = std::sqrt(
                std::pow(proj_x - detection.bbox_center_x, 2.0F) +
                std::pow(proj_y - detection.bbox_center_y, 2.0F));
            if (proj_dist_2d > 0.25F) {
                return 1.0F;
            }
        } else {
            return 1.0F;
        }
    }

    // -------------------------------------------------------------------------
    // Track-side bbox
    // -------------------------------------------------------------------------
    const float track_cx =
        (track.bbox_center_x > 0.0F)
            ? track.bbox_center_x
            : track.smooth_bbox_cx;

    const float track_cy =
        (track.bbox_center_y > 0.0F)
            ? track.bbox_center_y
            : track.smooth_bbox_cy;

    const float track_w =
        (track.bbox_width > 0.0F)
            ? track.bbox_width
            : track.smooth_bbox_w;

    const float track_h =
        (track.bbox_height > 0.0F)
            ? track.bbox_height
            : track.smooth_bbox_h;

    const float assoc_cx = have_proj ? proj_x : track_cx;
    const float assoc_cy = have_proj ? proj_y : track_cy;

    // -------------------------------------------------------------------------
    // IoU
    // -------------------------------------------------------------------------
    const float iou =
        computeIoU(assoc_cx, assoc_cy,
                   track_w, track_h,
                   detection.bbox_center_x,
                   detection.bbox_center_y,
                   detection.bbox_width,
                   detection.bbox_height);

    const float score_iou = iou;

    // -------------------------------------------------------------------------
    // Image centre distance
    // -------------------------------------------------------------------------
    const float dist_2d =
        std::sqrt(
            std::pow(assoc_cx - detection.bbox_center_x, 2.0F) +
            std::pow(assoc_cy - detection.bbox_center_y, 2.0F));

    const float score_center =
        std::exp(-dist_2d / 0.15F);

    // -------------------------------------------------------------------------
    // Size consistency
    // -------------------------------------------------------------------------
    const float area_track = track_w * track_h;
    const float area_det =
        detection.bbox_width * detection.bbox_height;

    float score_size = 0.0F;

    if (area_track > 1e-6F && area_det > 1e-6F) {
        const float ratio =
            (area_track < area_det)
                ? (area_track / area_det)
                : (area_det / area_track);

        score_size = ratio;
    }

    // -------------------------------------------------------------------------
    // Combine
    // -------------------------------------------------------------------------
    float combined_score;

    if (have_3d) {
        if (lost_track) {
            combined_score =
                0.60F * score_3d +
                0.20F * score_center +
                0.10F * score_iou +
                0.10F * score_size;
        } else {
            combined_score =
                0.50F * score_3d +
                0.25F * score_center +
                0.15F * score_iou +
                0.10F * score_size;
        }
    } else {
        combined_score =
            0.50F * score_center +
            0.35F * score_iou +
            0.15F * score_size;
    }

    // Operator-lock boost.
    if (selected_target_id > 0U &&
        track.id == selected_target_id) {

        combined_score =
            std::min(1.0F, combined_score + 0.15F);
    }

    return 1.0F - combined_score;
}

bool AssociationManager::classesCompatible(const Track& track,
                                           const messages::msg::Detection& detection) const
{
    return track.class_id == detection.class_id || track.class_name == detection.class_name;
}

// =============================================================================
//  Hungarian (Munkres) algorithm — O(n³) implementation on square cost matrix.
//  Returns assignment[row] = col, or -1 if unassigned.
// =============================================================================

std::vector<int> AssociationManager::hungarian(const std::vector<std::vector<double>>& cost)
{
    const int N = static_cast<int>(cost.size());
    if (N == 0) return {};

    const int M = static_cast<int>(cost[0].size());
    const int dim = std::max(N, M);

    // Pad to square with large penalty
    constexpr double BIG = 1.0e9;
    std::vector<std::vector<double>> C(dim, std::vector<double>(dim, BIG));
    for (int r = 0; r < N; ++r) {
        for (int c = 0; c < M; ++c) {
            C[r][c] = cost[r][c];
        }
    }

    // Standard Munkres steps
    std::vector<double> u(dim + 1, 0.0), v(dim + 1, 0.0);
    std::vector<int>    p(dim + 1, 0), way(dim + 1, 0);

    for (int i = 1; i <= dim; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minval(dim + 1, BIG);
        std::vector<bool>   used(dim + 1, false);
        do {
            used[j0] = true;
            int i0 = p[j0];
            double delta = std::numeric_limits<double>::max();
            int j1 = -1;
            for (int j = 1; j <= dim; ++j) {
                if (!used[j]) {
                    double cur = C[i0 - 1][j - 1] - u[i0] - v[j];
                    if (cur < minval[j]) {
                        minval[j] = cur;
                        way[j] = j0;
                    }
                    if (minval[j] < delta) {
                        delta = minval[j];
                        j1 = j;
                    }
                }
            }
            if (j1 == -1) {
                break;
            }
            for (int j = 0; j <= dim; ++j) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minval[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    // Extract assignment: p[j] = row assigned to column j (1-indexed)
    std::vector<int> ans(N, -1);
    for (int j = 1; j <= dim; ++j) {
        if (p[j] >= 1 && p[j] <= N && (j - 1) < M) {
            ans[p[j] - 1] = j - 1;
        }
    }
    return ans;
}

// =============================================================================
//  Main association entry point — cascaded Hungarian assignment
// =============================================================================

void AssociationManager::associate(const std::vector<Track>& tracks,
                                   const std::vector<messages::msg::Detection>& detections,
                                   std::vector<std::pair<size_t, size_t>>& matches,
                                   std::vector<size_t>& unmatched_tracks,
                                   std::vector<size_t>& unmatched_detections,
                                   uint32_t selected_target_id,
                                   const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                                   const rclcpp::Time& stamp) const
{
    matches.clear();
    unmatched_tracks.clear();
    unmatched_detections.clear();

    if (tracks.empty() || detections.empty()) {
        for (size_t i = 0; i < tracks.size(); ++i)    unmatched_tracks.push_back(i);
        for (size_t i = 0; i < detections.size(); ++i) unmatched_detections.push_back(i);
        return;
    }

    // Look up transform from world to camera optical frame once
    geometry_msgs::msg::TransformStamped transform_world_to_cam;
    bool has_transform = false;
    try {
        if (tf_buffer && tf_buffer->canTransform("camera_color_optical_frame", "world",
                                                 stamp, tf2::durationFromSec(0.02))) {
            transform_world_to_cam = tf_buffer->lookupTransform("camera_color_optical_frame", "world",
                                                                stamp);
            has_transform = true;
        }
    } catch (const std::exception&) {
        // Ignore TF lookup errors during startup/transitions
    }

    // Track index sets: first pass = CONFIRMED, second pass = TENTATIVE
    std::vector<std::vector<size_t>> track_passes;
    {
        std::vector<size_t> confirmed_idxs, tentative_idxs;
        for (size_t i = 0; i < tracks.size(); ++i) {
            if (tracks[i].state == TrackState::CONFIRMED ||
                tracks[i].state == TrackState::TEMPORARILY_LOST) {
                confirmed_idxs.push_back(i);
            } else {
                tentative_idxs.push_back(i);
            }
        }
        track_passes.push_back(std::move(confirmed_idxs));
        track_passes.push_back(std::move(tentative_idxs));
    }

    // Available detections (index into original detections vector)
    std::vector<size_t> avail_dets;
    avail_dets.reserve(detections.size());
    for (size_t i = 0; i < detections.size(); ++i) avail_dets.push_back(i);

    std::vector<bool> track_used(tracks.size(), false);

    // -------------------------------------------------------------------------
    // Run one Hungarian pass per cascade level
    // -------------------------------------------------------------------------
    for (const auto& pass_track_idxs : track_passes)
    {
        if (pass_track_idxs.empty()) continue;
        if (avail_dets.empty()) break;

        const size_t Nt = pass_track_idxs.size();
        const size_t Nd = avail_dets.size();

        // Build cost matrix [Nt × Nd]
        std::vector<std::vector<double>> cost_matrix(Nt, std::vector<double>(Nd, 1.0));

        for (size_t ti = 0; ti < Nt; ++ti) {
            const size_t track_idx = pass_track_idxs[ti];
            const auto& track = tracks[track_idx];
            for (size_t di = 0; di < Nd; ++di) {
                const size_t det_idx = avail_dets[di];
                const auto& det = detections[det_idx];
                if (!classesCompatible(track, det)) {
                    cost_matrix[ti][di] = 1.0;
                    continue;
                }
                const float cost = computeCost(track, det, selected_target_id, transform_world_to_cam, has_transform);
                cost_matrix[ti][di] = static_cast<double>(cost);
            }
        }

        // Hungarian assignment
        const auto assignment = hungarian(cost_matrix);

        // Operator-lock threshold: more permissive for selected target
        for (size_t ti = 0; ti < Nt; ++ti) {
            const int col = assignment[ti];
            if (col < 0) continue;

            const size_t track_idx = pass_track_idxs[ti];
            const size_t det_idx   = avail_dets[static_cast<size_t>(col)];
            const auto& track = tracks[track_idx];

            const double cost_val = cost_matrix[ti][static_cast<size_t>(col)];
            double threshold = 1.0 - association_threshold_;
            if ((selected_target_id > 0U && track.id == selected_target_id) ||
                track.state == TrackState::TEMPORARILY_LOST) {
                threshold = 1.0 - (association_threshold_ * 0.5);   // more permissive for selected or lost tracks
            }

            const auto& det = detections[det_idx];
            bool have_3d = track.kf.initialized() && det.has_position;
            double dist_3d = -1.0;
            if (have_3d) {
                const double dx = track.kf.px() - det.position_3d.x;
                const double dy = track.kf.py() - det.position_3d.y;
                const double dz = track.kf.pz() - det.position_3d.z;
                dist_3d = std::sqrt(dx*dx + dy*dy + dz*dz);
            }
            double score = 1.0 - cost_val;

            if (cost_val <= threshold) {
                // Valid match
                matches.emplace_back(track_idx, det_idx);
                track_used[track_idx] = true;

                std::string state_str =
                    (track.state == TrackState::CONFIRMED)        ? "CONFIRMED"  :
                    (track.state == TrackState::TEMPORARILY_LOST) ? "LOST"       :
                    (track.state == TrackState::TENTATIVE)        ? "TENTATIVE"  : "DELETED";

                std::cout << "[ASSOC] Track Association: Old ID: " << track.id
                          << " | New Detection: " << det_idx
                          << " | Association Score: " << std::fixed << std::setprecision(3) << score
                          << " | Cost: " << cost_val << " <= Thr: " << threshold
                          << " (" << state_str << ")"
                          << " => MATCHED\n";
            } else {
                std::string reject_reason = "Cost " + std::to_string(cost_val) + " > threshold " + std::to_string(threshold);
                if (cost_val >= 1.0) {
                    if (!classesCompatible(track, det)) {
                        reject_reason = "Classes incompatible (" + track.class_name + " vs " + det.class_name + ")";
                    } else {
                        double gate = world_gate_m_;
                        if (selected_target_id > 0U && track.id == selected_target_id) {
                            gate = world_gate_m_ * 2.0;
                        }
                        reject_reason = "Distance " + std::to_string(dist_3d) + "m exceeded world search gate (" + std::to_string(gate) + "m)";
                    }
                }
                std::cout << "[ASSOC] Track Association: Old ID: " << track.id
                          << " | New Detection: " << det_idx
                          << " | Association Score: " << std::fixed << std::setprecision(3) << score
                          << " => REJECTED | Reason for rejecting an association: " << reject_reason << "\n";
            }
        }

        // Remove matched detections from avail_dets for next cascade pass
        {
            std::vector<size_t> matched_det_indices;
            matched_det_indices.reserve(matches.size());
            for (const auto& [ti, di] : matches) {
                matched_det_indices.push_back(di);
            }
            auto new_end = std::remove_if(avail_dets.begin(), avail_dets.end(), [&](size_t di) {
                return std::find(matched_det_indices.begin(), matched_det_indices.end(), di) != matched_det_indices.end();
            });
            avail_dets.erase(new_end, avail_dets.end());
        }
    }

    // Collect unmatched tracks and detections
    for (size_t i = 0; i < tracks.size(); ++i) {
        if (!track_used[i]) {
            unmatched_tracks.push_back(i);
        }
    }
    for (size_t di : avail_dets) {
        unmatched_detections.push_back(di);
    }
}

}  // namespace tracker
