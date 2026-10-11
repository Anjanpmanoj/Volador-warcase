#include "tracker/tracker_node.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/image_encodings.hpp"
#include "opencv2/opencv.hpp"
#include <iomanip>
#include <sstream>

namespace tracker
{

TrackerNode::TrackerNode()
: Node("tracker_node")
{
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    declare_parameter("camera.fx",                       270.0);
    declare_parameter("camera.fy",                       270.0);
    declare_parameter("camera.cx",                       320.0);
    declare_parameter("camera.cy",                       240.0);
    declare_parameter("ground_z",                        0.0);
    declare_parameter("tracker_type",                    "ByteTrack");
    declare_parameter("model_path",                      "/home/adhithyan/tank_ai_ws/models/ostrack.onnx");
    declare_parameter("use_gpu",                         false);
    declare_parameter("confidence_threshold",            0.35);
    declare_parameter("max_track_age",                   10.0);
    declare_parameter("operator_loss_timeout",           10.0);
    declare_parameter("min_confirmed_frames",            3);
    declare_parameter("association_threshold",           0.5);
    declare_parameter("velocity_window",                 5);
    declare_parameter("new_track_confidence_threshold",  0.3);
    declare_parameter("duplicate_iou_threshold",         0.85);
    declare_parameter("max_history_size",                20);
    declare_parameter("image_topic",                     "/camera");

    // ---- New robust-tracking parameters ----
    declare_parameter("kalman_process_noise_std",        0.5);
    declare_parameter("kalman_measurement_noise_std",    0.3);
    declare_parameter("bbox_smoothing_alpha",            0.5);
    declare_parameter("world_gate_m",                    8.0);
    declare_parameter("debug_association",               false);

    tracker_type_         = get_parameter("tracker_type").as_string();
    max_track_age_        = get_parameter("max_track_age").as_double();
    operator_loss_timeout_= get_parameter("operator_loss_timeout").as_double();
    min_confirmed_frames_ = get_parameter("min_confirmed_frames").as_int();
    association_threshold_= get_parameter("association_threshold").as_double();
    velocity_window_      = get_parameter("velocity_window").as_int();
    image_topic_          = get_parameter("image_topic").as_string();

    const auto new_track_confidence_threshold  = get_parameter("new_track_confidence_threshold").as_double();
    const auto duplicate_iou_threshold         = get_parameter("duplicate_iou_threshold").as_double();
    const auto max_history_size                = get_parameter("max_history_size").as_int();
    const auto kalman_process_noise_std        = get_parameter("kalman_process_noise_std").as_double();
    const auto kalman_measurement_noise_std    = get_parameter("kalman_measurement_noise_std").as_double();
    const auto bbox_smoothing_alpha            = get_parameter("bbox_smoothing_alpha").as_double();
    const auto world_gate_m                    = get_parameter("world_gate_m").as_double();
    const auto debug_association               = get_parameter("debug_association").as_bool();

    event_manager_    = std::make_unique<EventManager>(this);
    log_manager_      = std::make_unique<LogManager>(this);
    detection_manager_= std::make_unique<DetectionManager>(this);
    track_manager_    = std::make_unique<TrackManager>(this, event_manager_.get(), log_manager_.get());

    track_manager_->init(association_threshold_,
                         max_track_age_,
                         min_confirmed_frames_,
                         velocity_window_,
                         new_track_confidence_threshold,
                         duplicate_iou_threshold,
                         max_history_size,
                         operator_loss_timeout_,
                         kalman_process_noise_std,
                         kalman_measurement_noise_std,
                         bbox_smoothing_alpha,
                         world_gate_m,
                         debug_association);

    detections_sub_ = create_subscription<messages::msg::DetectionArray>(
        "/targets/detections", 10,
        std::bind(&TrackerNode::detectionsCallback, this, std::placeholders::_1));

    tracked_targets_pub_ = create_publisher<messages::msg::TrackedTargetArray>("/targets/tracked", 10);
    target_state_pub_    = create_publisher<messages::msg::TargetStateArray>("/targets/state", 10);
    target_state_single_pub_ = create_publisher<messages::msg::TargetState>("/targets/target_state", 10);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, 10,
        std::bind(&TrackerNode::imageCallback, this, std::placeholders::_1));

    selected_target_sub_ = create_subscription<messages::msg::SelectedTarget>(
        "/mission/selected_target", 10,
        [this](const messages::msg::SelectedTarget::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(tracker_mutex_);
            selected_target_id_ = msg->valid ? msg->target_id : 0U;
        });

    annotated_image_pub_ = create_publisher<sensor_msgs::msg::Image>("/detector/annotated_image", 10);

    log_manager_->logInfo("Tracker node initialised | type=" + tracker_type_ +
                          " | KF_q=" + std::to_string(kalman_process_noise_std) +
                          " | KF_r=" + std::to_string(kalman_measurement_noise_std) +
                          " | bbox_alpha=" + std::to_string(bbox_smoothing_alpha) +
                          " | world_gate=" + std::to_string(world_gate_m) + "m" +
                          " | debug_assoc=" + (debug_association ? "ON" : "OFF"));
}

TrackerNode::~TrackerNode() = default;

// =============================================================================
//  Detection callback
// =============================================================================

void TrackerNode::detectionsCallback(const messages::msg::DetectionArray::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(tracker_mutex_);

    const auto stamp   = rclcpp::Time(msg->header.stamp);
    auto detections    = detection_manager_->processDetections(msg);

    // Look up transform from world to camera frame once
    geometry_msgs::msg::TransformStamped transform_world_to_cam;
    bool has_transform = false;
    try {
        if (tf_buffer_->canTransform("world", "camera_color_optical_frame",
                                     stamp, tf2::durationFromSec(0.02))) {
            transform_world_to_cam = tf_buffer_->lookupTransform(
                "world", "camera_color_optical_frame", stamp);
            has_transform = true;
        }
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Tracker TF ground projection lookup failed: %s", ex.what());
    }

    // --- Ground projection for 2-D detections ---
    for (auto& det : detections) {
        if (!det.has_position && has_transform) {
            double FX = 270.0, FY = 270.0, CX = 320.0, CY = 240.0;
            get_parameter("camera.fx", FX);
            get_parameter("camera.fy", FY);
            get_parameter("camera.cx", CX);
            get_parameter("camera.cy", CY);
            const double u = det.bbox_center_x * 640.0;
            const double v = det.bbox_center_y * 480.0;
            const double rx = (u - CX) / FX;
            const double ry = (v - CY) / FY;
            const double rz = 1.0;

            const double tx = transform_world_to_cam.transform.translation.x;
            const double ty = transform_world_to_cam.transform.translation.y;
            const double tz = transform_world_to_cam.transform.translation.z;

            tf2::Quaternion q(transform_world_to_cam.transform.rotation.x,
                              transform_world_to_cam.transform.rotation.y,
                              transform_world_to_cam.transform.rotation.z,
                              transform_world_to_cam.transform.rotation.w);
            tf2::Matrix3x3 rot(q);
            tf2::Vector3   r_cam(rx, ry, rz);
            tf2::Vector3   r_world = rot * r_cam;

            double ground_z = 0.0;
            get_parameter("ground_z", ground_z);
            if (std::abs(r_world.z()) > 1e-3) {
                const double t = -(tz - ground_z) / r_world.z();
                if (t > 0.0) {
                    det.position_3d.x  = tx + t * r_world.x();
                    det.position_3d.y  = ty + t * r_world.y();
                    det.position_3d.z  = ground_z;
                    det.has_position   = true;
                    det.frame_id       = "world";
                }
            }
        }
    }

    // --- Run tracker update ---
    track_manager_->update(detections, stamp, selected_target_id_, tf_buffer_, latest_image_);

    // --- Release lock if selected target disappeared ---
    if (selected_target_id_ > 0U) {
        bool selected_exists = false;
        for (const auto& track : track_manager_->getTracks()) {
            if (track.id == selected_target_id_) { selected_exists = true; break; }
        }
        if (!selected_exists) { selected_target_id_ = 0U; }
    }

    // --- 1 Hz diagnostics ---
    static rclcpp::Time last_diag_time(0, 0, get_clock()->get_clock_type());
    if (last_diag_time.nanoseconds() == 0U) { last_diag_time = stamp; }
    if ((stamp - last_diag_time).seconds() >= 1.0) {
        last_diag_time = stamp;
        std::stringstream ss;
        ss << "\n================ TRACKER DIAGNOSTICS ================\n";
        ss << "Frame stamp: " << stamp.nanoseconds()
           << " | TF: " << (has_transform ? "OK" : "FAIL")
           << " | Detections: " << detections.size()
           << " | Tracks: " << track_manager_->getTracks().size() << "\n";
        for (const auto& track : track_manager_->getTracks()) {
            const char* state_str =
                (track.state == TrackState::CONFIRMED)        ? "CONFIRMED"  :
                (track.state == TrackState::TEMPORARILY_LOST) ? "LOST"       :
                (track.state == TrackState::TENTATIVE)        ? "TENTATIVE"  : "DELETED";

            const double age      = (stamp - track.start_time).seconds();
            const bool   is_sel   = (selected_target_id_ > 0 && track.id == selected_target_id_);
            const double timeout  = is_sel ? operator_loss_timeout_ : max_track_age_;
            const double countdown = std::max(0.0, timeout - (stamp - track.last_detection_time).seconds());

            ss << "Track " << track.id
               << " | " << state_str
               << " | Age: "      << std::fixed << std::setprecision(1) << age << "s"
               << " | Hits: "     << track.consecutive_hits
               << " | Misses: "   << track.consecutive_misses
               << " | Conf: "     << std::fixed << std::setprecision(2) << track.confidence
               << " | has_pos: "  << (track.has_position ? "Y" : "N")
               << " | Pub_pos: [" << std::fixed << std::setprecision(1)
                                   << track.position.x << ", " << track.position.y << ", " << track.position.z << "]"
               << " | KF_pos: ["  << std::fixed << std::setprecision(1)
                                   << track.kf.px() << ", " << track.kf.py() << ", " << track.kf.pz() << "]"
               << " | KF_vel: ["  << std::fixed << std::setprecision(2)
                                   << track.kf.vx() << ", " << track.kf.vy() << "]"
               << " | KF_σ: ["    << std::fixed << std::setprecision(2)
                                   << track.kf.sigma_x() << ", " << track.kf.sigma_y() << ", " << track.kf.sigma_z() << "]"
               << " | Sel: "      << (is_sel ? "YES" : "no")
               << " | Countdown: ";
            if (track.consecutive_misses > 0) {
                ss << std::fixed << std::setprecision(1) << countdown << "s";
            } else {
                ss << "N/A";
            }
            ss << " | Det: " << track.last_matched_detection_id << "\n";
        }
        ss << "=====================================================\n";
        std::cout << ss.str() << std::flush;
    }

    // --- Publish tracked targets & TargetStateArray ---
    messages::msg::TrackedTargetArray tracked_targets;
    tracked_targets.header            = msg->header;
    tracked_targets.interface_version = 1;
    tracked_targets.targets.reserve(track_manager_->getTracks().size());

    messages::msg::TargetStateArray target_states;
    target_states.header              = msg->header;
    target_states.interface_version   = 1;
    target_states.targets.reserve(track_manager_->getTracks().size());

    for (const auto& track : track_manager_->getTracks()) {
        if (!track.confirmed && track.state != TrackState::TEMPORARILY_LOST) continue;

        messages::msg::TrackedTarget target;
        target.header.stamp  = msg->header.stamp;
        target.header.frame_id = track.frame_id.empty() ? msg->header.frame_id : track.frame_id;
        target.interface_version    = 1;
        target.target_id            = track.id;
        target.class_id             = track.class_id;
        target.class_name           = track.class_name;
        target.position             = track.position;
        target.velocity             = track.velocity;
        target.confidence           = track.confidence;
        target.age_seconds          = static_cast<float>((stamp - track.start_time).seconds());
        target.selected             = (selected_target_id_ > 0 && track.id == selected_target_id_);
        target.destroyed            = false;
        target.frame_id             = target.header.frame_id;
        target.sensor_source        = track.sensor_source.empty() ? "detector" : track.sensor_source;
        target.thermal_confidence   = 0.0F;
        target.segmentation_confidence = 0.0F;
        target.damage_probability   = 0.0F;
        target.consecutive_misses   = track.consecutive_misses;

        // When visible, use current detection bbox directly so it remains attached to target.
        // Fall back to smoothed bbox only when temporarily lost.
        if (track.consecutive_misses == 0) {
            target.bbox_center_x = track.bbox_center_x;
            target.bbox_center_y = track.bbox_center_y;
            target.bbox_width    = track.bbox_width;
            target.bbox_height   = track.bbox_height;
        } else {
            target.bbox_center_x = track.smooth_bbox_cx;
            target.bbox_center_y = track.smooth_bbox_cy;
            target.bbox_width    = track.smooth_bbox_w;
            target.bbox_height   = track.smooth_bbox_h;
        }

        tracked_targets.targets.push_back(std::move(target));

        // Build TargetState abstraction
        messages::msg::TargetState state_msg;
        state_msg.header = target.header;
        state_msg.interface_version = 1U;
        state_msg.target_id = track.id;
        state_msg.class_id = track.class_id;
        state_msg.class_name = track.class_name;
        state_msg.position = track.position;
        state_msg.velocity = track.velocity;
        state_msg.confidence = track.confidence;

        // 0=TENTATIVE, 1=CONFIRMED, 2=COASTING, 3=LOST
        if (track.state == TrackState::TEMPORARILY_LOST) {
            state_msg.track_state = 2U; // COASTING
            state_msg.track_state_name = "COASTING";
        } else if (track.state == TrackState::CONFIRMED) {
            state_msg.track_state = 1U; // CONFIRMED
            state_msg.track_state_name = "CONFIRMED";
        } else {
            state_msg.track_state = 0U; // TENTATIVE
            state_msg.track_state_name = "TENTATIVE";
        }

        state_msg.last_update_time = rclcpp::Time(track.last_detection_time);
        state_msg.time_since_last_update_sec = static_cast<float>((stamp - track.last_detection_time).seconds());
        state_msg.predicted_position = track.predicted_position;
        state_msg.predicted_velocity = track.velocity;

        // Populate position covariance diagonal from KF state
        if (track.kf.initialized()) {
            const double sx = track.kf.sigma_x();
            const double sy = track.kf.sigma_y();
            const double sz = track.kf.sigma_z();
            state_msg.position_covariance = {
                sx * sx, 0.0, 0.0,
                0.0, sy * sy, 0.0,
                0.0, 0.0, sz * sz
            };
        }

        if (track.consecutive_misses == 0) {
            state_msg.bbox_center_x = track.bbox_center_x;
            state_msg.bbox_center_y = track.bbox_center_y;
            state_msg.bbox_width    = track.bbox_width;
            state_msg.bbox_height   = track.bbox_height;
        } else {
            state_msg.bbox_center_x = track.smooth_bbox_cx;
            state_msg.bbox_center_y = track.smooth_bbox_cy;
            state_msg.bbox_width    = track.smooth_bbox_w;
            state_msg.bbox_height   = track.smooth_bbox_h;
        }

        target_states.targets.push_back(std::move(state_msg));
    }

    tracked_targets_pub_->publish(std::move(tracked_targets));
    target_state_pub_->publish(std::move(target_states));

    // --- Publish single TargetState for locked target ---
    tracker::TargetState locked_state = track_manager_->getLockedTargetState();
    if (locked_state.valid || track_manager_->getTrackingState() != tracker::TrackingState::IDLE) {
        messages::msg::TargetState single_state;
        single_state.header.stamp = msg->header.stamp;
        single_state.header.frame_id = "world";
        single_state.interface_version = 1U;
        single_state.target_id = locked_state.track_id;
        single_state.class_id = 0U;
        single_state.class_name = "";
        single_state.position = locked_state.position;
        single_state.velocity = locked_state.velocity;
        single_state.confidence = locked_state.confidence;
        single_state.track_state = locked_state.track_state;
        single_state.track_state_name = locked_state.track_state_name;
        single_state.last_update_time = locked_state.timestamp;
        single_state.time_since_last_update_sec = static_cast<float>((stamp - locked_state.timestamp).seconds());
        single_state.predicted_position = locked_state.position;
        single_state.predicted_velocity = locked_state.velocity;

        single_state.bbox_center_x = locked_state.bbox.x;
        single_state.bbox_center_y = locked_state.bbox.y;
        single_state.bbox_width = locked_state.bbox.width;
        single_state.bbox_height = locked_state.bbox.height;

        target_state_single_pub_->publish(single_state);
    } else {
        messages::msg::TargetState single_state;
        single_state.header.stamp = msg->header.stamp;
        single_state.interface_version = 1U;
        single_state.target_id = 0U;
        single_state.track_state = 3U; // LOST
        single_state.track_state_name = "LOST";
        target_state_single_pub_->publish(single_state);
    }
}

// =============================================================================
//  Image annotation callback
// =============================================================================

void TrackerNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(tracker_mutex_);
    latest_image_ = msg;

    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
        return;
    }
    if (cv_ptr->image.empty()) return;

    const int IMG_W = cv_ptr->image.cols;
    const int IMG_H = cv_ptr->image.rows;

    // Look up transform from camera frame to world once
    const auto stamp = rclcpp::Time(msg->header.stamp);
    geometry_msgs::msg::TransformStamped transform_cam_to_world;
    bool has_transform = false;
    try {
        if (tf_buffer_ && tf_buffer_->canTransform("camera_color_optical_frame", "world",
                                                   stamp, tf2::durationFromSec(0.02))) {
            transform_cam_to_world = tf_buffer_->lookupTransform("camera_color_optical_frame", "world",
                                                                 stamp);
            has_transform = true;
        }
    } catch (...) {
        // Ignore TF lookup errors during startup/transitions
    }

    for (const auto& track : track_manager_->getTracks()) {
        if (!track.confirmed) continue;

        const bool is_selected = (selected_target_id_ > 0 && track.id == selected_target_id_);
        const bool is_lost     = (track.state == TrackState::TEMPORARILY_LOST);

        // ---- Draw bounding box ----
        // When the target is visible (consecutive_misses == 0), the bounding box MUST be
        // based on the current detection and remain attached to the tank's visible outline.
        // Do NOT replace with drifting KF prediction while the target is actively detected.
        float draw_cx = track.bbox_center_x;
        float draw_cy = track.bbox_center_y;
        float draw_w  = track.bbox_width;
        float draw_h  = track.bbox_height;

        // If temporarily lost, fall back to smoothed bbox or reproject KF world position
        if (is_lost)
        {
            draw_cx = track.smooth_bbox_cx;
            draw_cy = track.smooth_bbox_cy;
            draw_w  = track.smooth_bbox_w;
            draw_h  = track.smooth_bbox_h;

            if (track.kf.initialized() && has_transform)
            {
                const double tx = transform_cam_to_world.transform.translation.x;
                const double ty = transform_cam_to_world.transform.translation.y;
                const double tz = transform_cam_to_world.transform.translation.z;

                const double qx = transform_cam_to_world.transform.rotation.x;
                const double qy = transform_cam_to_world.transform.rotation.y;
                const double qz = transform_cam_to_world.transform.rotation.z;
                const double qw = transform_cam_to_world.transform.rotation.w;

                const double r00 = 1.0 - 2.0 * (qy*qy + qz*qz);
                const double r01 = 2.0 * (qx*qy - qz*qw);
                const double r02 = 2.0 * (qx*qz + qy*qw);

                const double r10 = 2.0 * (qx*qy + qz*qw);
                const double r11 = 1.0 - 2.0 * (qx*qx + qz*qz);
                const double r12 = 2.0 * (qy*qz - qx*qw);

                const double r20 = 2.0 * (qx*qz - qy*qw);
                const double r21 = 2.0 * (qy*qz + qx*qw);
                const double r22 = 1.0 - 2.0 * (qx*qx + qy*qy);

                const double wx = track.kf.px();
                const double wy = track.kf.py();
                const double wz = track.kf.pz();

                const double cx_c = r00*wx + r01*wy + r02*wz + tx;
                const double cy_c = r10*wx + r11*wy + r12*wz + ty;
                const double cz_c = r20*wx + r21*wy + r22*wz + tz;

                if (cz_c > 0.1)
                {
                    double FX = 270.0, FY = 270.0, CX = 320.0, CY = 240.0;
                    get_parameter("camera.fx", FX);
                    get_parameter("camera.fy", FY);
                    get_parameter("camera.cx", CX);
                    get_parameter("camera.cy", CY);

                    draw_cx = static_cast<float>((FX * (cx_c / cz_c) + CX) / IMG_W);
                    draw_cy = static_cast<float>((FY * (cy_c / cz_c) + CY) / IMG_H);
                }
            }
        }

        const int x1 = static_cast<int>((draw_cx - draw_w * 0.5F) * IMG_W);
        const int y1 = static_cast<int>((draw_cy - draw_h * 0.5F) * IMG_H);
        const int bw = static_cast<int>(draw_w * IMG_W);
        const int bh = static_cast<int>(draw_h * IMG_H);

        cv::Scalar color;
        int thickness;
        if (is_selected) {
            color     = cv::Scalar(0, 0, 255);    // Red — operator-locked target
            thickness = 3;
        } else if (is_lost) {
            color     = cv::Scalar(0, 255, 255);  // Yellow — temporarily lost
            thickness = 1;
        } else {
            color     = cv::Scalar(0, 255, 0);    // Green — normal confirmed track
            thickness = 2;
        }

        cv::rectangle(cv_ptr->image, cv::Rect(x1, y1, bw, bh), color, thickness);

        // ---- Draw KF-predicted centre when in lost state ----
        if (is_lost && track.kf.initialized() && has_transform) {
            float proj_x = 0.0F, proj_y = 0.0F;
            bool  proj_ok = false;
            
            const double tx = transform_cam_to_world.transform.translation.x;
            const double ty = transform_cam_to_world.transform.translation.y;
            const double tz = transform_cam_to_world.transform.translation.z;
            const double qx = transform_cam_to_world.transform.rotation.x;
            const double qy = transform_cam_to_world.transform.rotation.y;
            const double qz = transform_cam_to_world.transform.rotation.z;
            const double qw = transform_cam_to_world.transform.rotation.w;
            const double r00 = 1.0-2.0*(qy*qy+qz*qz), r01 = 2.0*(qx*qy-qz*qw), r02 = 2.0*(qx*qz+qy*qw);
            const double r10 = 2.0*(qx*qy+qz*qw), r11 = 1.0-2.0*(qx*qx+qz*qz), r12 = 2.0*(qy*qz-qx*qw);
            const double r20 = 2.0*(qx*qz-qy*qw), r21 = 2.0*(qy*qz+qx*qw), r22 = 1.0-2.0*(qx*qx+qy*qy);
            const double kx = track.kf.px(), ky = track.kf.py(), kz = track.kf.pz();
            const double cx_c = r00*kx+r01*ky+r02*kz+tx;
            const double cy_c = r10*kx+r11*ky+r12*kz+ty;
            const double cz_c = r20*kx+r21*ky+r22*kz+tz;
            double FX = 270.0, FY = 270.0, CX = 320.0, CY = 240.0;
            get_parameter("camera.fx", FX);
            get_parameter("camera.fy", FY);
            get_parameter("camera.cx", CX);
            get_parameter("camera.cy", CY);
            if (cz_c > 0.1) {
                proj_x = static_cast<float>((FX*(cx_c/cz_c)+CX));
                proj_y = static_cast<float>((FY*(cy_c/cz_c)+CY));
                proj_ok = true;
            }

            if (proj_ok) {
                const int px = static_cast<int>(proj_x);
                const int py = static_cast<int>(proj_y);
                // Draw cyan cross at predicted position
                const cv::Scalar cyan(255, 255, 0);
                cv::drawMarker(cv_ptr->image, cv::Point(px, py), cyan,
                               cv::MARKER_CROSS, 20, 2);
            }
        }

        // ---- Draw published track.position projected marker (magenta diamond) ----
        if (track.has_position && has_transform) {
            const double tx = transform_cam_to_world.transform.translation.x;
            const double ty = transform_cam_to_world.transform.translation.y;
            const double tz = transform_cam_to_world.transform.translation.z;
            const double qx = transform_cam_to_world.transform.rotation.x;
            const double qy = transform_cam_to_world.transform.rotation.y;
            const double qz = transform_cam_to_world.transform.rotation.z;
            const double qw = transform_cam_to_world.transform.rotation.w;
            const double r00 = 1.0-2.0*(qy*qy+qz*qz), r01 = 2.0*(qx*qy-qz*qw), r02 = 2.0*(qx*qz+qy*qw);
            const double r10 = 2.0*(qx*qy+qz*qw), r11 = 1.0-2.0*(qx*qx+qz*qz), r12 = 2.0*(qy*qz-qx*qw);
            const double r20 = 2.0*(qx*qz-qy*qw), r21 = 2.0*(qy*qz+qx*qw), r22 = 1.0-2.0*(qx*qx+qy*qy);
            const double pw_x = track.position.x, pw_y = track.position.y, pw_z = track.position.z;
            const double pc_x = r00*pw_x+r01*pw_y+r02*pw_z+tx;
            const double pc_y = r10*pw_x+r11*pw_y+r12*pw_z+ty;
            const double pc_z = r20*pw_x+r21*pw_y+r22*pw_z+tz;
            if (pc_z > 0.1) {
                double FX = 270.0, FY = 270.0, CX = 320.0, CY = 240.0;
                get_parameter("camera.fx", FX);
                get_parameter("camera.fy", FY);
                get_parameter("camera.cx", CX);
                get_parameter("camera.cy", CY);
                const int ppx = static_cast<int>(FX*(pc_x/pc_z)+CX);
                const int ppy = static_cast<int>(FY*(pc_y/pc_z)+CY);
                const cv::Scalar magenta(255, 0, 255);
                cv::drawMarker(cv_ptr->image, cv::Point(ppx, ppy), magenta,
                               cv::MARKER_DIAMOND, 14, 2);
            }
        }

        // ---- Label ----
        std::string label;
        if (is_selected) {
            const char* st = (track.consecutive_misses == 0) ? "TRACKING" : "PREDICTED";
            label = "LOCKED | ID:" + std::to_string(track.id)
                  + " | " + st
                  + " | " + std::to_string(track.confidence).substr(0, 4);
            if (track.kf.initialized()) {
                label += " | σ:" + std::to_string(track.kf.sigma_x()).substr(0, 4)
                       + "," + std::to_string(track.kf.sigma_y()).substr(0, 4);
            }
        } else {
            label = "ID:" + std::to_string(track.id)
                  + (is_lost ? " [LOST]" : "")
                  + " | " + std::to_string(track.confidence).substr(0, 4);
        }

        cv::putText(cv_ptr->image, label,
                    cv::Point(x1, std::max(y1 - 5, 15)),
                    cv::FONT_HERSHEY_SIMPLEX,
                    is_selected ? 0.55 : 0.45,
                    color,
                    is_selected ? 2 : 1);
    }

    auto annotated_msg     = cv_ptr->toImageMsg();
    annotated_msg->header  = msg->header;
    annotated_image_pub_->publish(*annotated_msg);
}

}  // namespace tracker

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<tracker::TrackerNode>());
    rclcpp::shutdown();
    return 0;
}
