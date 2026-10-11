#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "messages/msg/detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tracker/kalman_filter.hpp"

namespace tracker
{

enum class TrackState
{
    TENTATIVE,
    CONFIRMED,
    TEMPORARILY_LOST,
    DELETED
};

struct Track
{
    uint32_t id{0U};
    uint32_t class_id{0U};
    std::string class_name;
    geometry_msgs::msg::Point position;
    geometry_msgs::msg::Vector3 velocity;
    float confidence{0.0F};

    // Raw (latest detection) bounding box — normalised [0,1]
    float bbox_center_x{0.0F};
    float bbox_center_y{0.0F};
    float bbox_width{0.0F};
    float bbox_height{0.0F};

    // EWMA-smoothed bounding box — used for display and association
    float smooth_bbox_cx{0.0F};
    float smooth_bbox_cy{0.0F};
    float smooth_bbox_w{0.0F};
    float smooth_bbox_h{0.0F};

    bool has_position{false};
    bool confirmed{false};
    uint32_t total_updates{0U};
    uint32_t consecutive_hits{0U};
    uint32_t consecutive_misses{0U};
    rclcpp::Time start_time;
    rclcpp::Time last_update_time;
    std::string frame_id;
    std::string sensor_source;
    std::deque<geometry_msgs::msg::Point> position_history;
    std::deque<rclcpp::Time> time_history;
    std::deque<float> confidence_history;

    TrackState state{TrackState::TENTATIVE};
    rclcpp::Time last_detection_time;
    geometry_msgs::msg::Point predicted_position;
    uint32_t last_matched_detection_id{0U};

    // ---- Kalman filter (6-state constant-velocity, world coordinates) ----
    KalmanFilter6 kf;
};

class TrackerAlgorithm
{
public:
    virtual ~TrackerAlgorithm() = default;

    virtual void init(double association_threshold,
                      double max_track_age,
                      int min_confirmed_frames,
                      int velocity_window) = 0;

    virtual void update(const std::vector<messages::msg::Detection>& detections,
                        const rclcpp::Time& stamp,
                        std::vector<Track>& active_tracks) = 0;
};

std::unique_ptr<TrackerAlgorithm> createTracker(const std::string& tracker_type);

}  // namespace tracker
