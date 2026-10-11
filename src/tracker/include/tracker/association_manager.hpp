#pragma once

#include <utility>
#include <vector>
#include <memory>

#include "tf2_ros/buffer.h"
#include "messages/msg/detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tracker/tracker.hpp"

namespace tracker
{

/**
 * @brief Multi-cue association with Hungarian assignment and ego-motion compensation.
 *
 * Association cost per (track, detection) pair combines:
 *   - World-space distance between KF-predicted position and detection 3D position (50%)
 *   - IoU between EWMA-smoothed track bbox and detection bbox                       (25%)
 *   - Ego-motion-compensated image-centre distance                                   (15%)
 *   - Bounding box size consistency                                                  (10%)
 *
 * Cascaded matching: first CONFIRMED tracks, then TENTATIVE tracks.
 * Global assignment via Munkres (Hungarian) algorithm.
 */
class AssociationManager
{
public:
    explicit AssociationManager(rclcpp::Node* node);

    void init(double association_threshold,
              double world_gate_m = 8.0,
              bool   debug_output = false);

    void associate(const std::vector<Track>& tracks,
                   const std::vector<messages::msg::Detection>& detections,
                   std::vector<std::pair<size_t, size_t>>& matches,
                   std::vector<size_t>& unmatched_tracks,
                   std::vector<size_t>& unmatched_detections,
                   uint32_t selected_target_id,
                   const std::shared_ptr<tf2_ros::Buffer>& tf_buffer,
                   const rclcpp::Time& stamp) const;

    float computeIoU(float cx1, float cy1, float w1, float h1,
                     float cx2, float cy2, float w2, float h2) const;

private:
    // Project a world-space 3-D point to normalised image coordinates [0,1].
    // Returns false if the transform is unavailable or point is behind the camera.
    bool projectWorldToImage(const geometry_msgs::msg::Point& world_pos,
                             float& img_x, float& img_y,
                             const geometry_msgs::msg::TransformStamped& transform) const;

    // Combined cost in [0, 1] (0 = perfect match, 1 = no match).
    float computeCost(const Track& track,
                      const messages::msg::Detection& detection,
                      uint32_t selected_target_id,
                      const geometry_msgs::msg::TransformStamped& transform,
                      bool has_transform) const;

    bool classesCompatible(const Track& track,
                           const messages::msg::Detection& detection) const;

    // Hungarian (Munkres) assignment on a square cost matrix.
    // Returns assignment[row] = column of assignment, or -1 if unassigned.
    static std::vector<int> hungarian(const std::vector<std::vector<double>>& cost);

    rclcpp::Node* node_;
    double association_threshold_{0.5};
    double world_gate_m_{8.0};       ///< Max 3-D world distance accepted (gate)
    bool   debug_output_{false};
};

}  // namespace tracker
