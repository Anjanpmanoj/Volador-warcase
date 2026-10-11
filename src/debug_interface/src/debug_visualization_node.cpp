#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"

// Workspace messages
#include "messages/msg/detection_array.hpp"
#include "messages/msg/tracked_target_array.hpp"
#include "messages/msg/target_history.hpp"
#include "messages/msg/mission_state.hpp"
#include "messages/msg/search_command.hpp"
#include "messages/msg/velocity_command.hpp"
#include "messages/msg/health_status.hpp"
#include "messages/msg/system_event.hpp"
#include "messages/msg/system_log.hpp"
#include "messages/msg/selected_target.hpp"
#include "messages/srv/select_target.hpp"
#include "px4_interface/msg/telemetry_state.hpp"

#include <map>
#include <string>
#include <vector>
#include <cmath>
#include <mutex>
#include <iomanip>

namespace debug_interface
{

struct TopicMonitor
{
    std::string name;
    rclcpp::Time last_received_time{0, 0, RCL_ROS_TIME};
    int message_count{0};
    double current_rate{0.0};
    bool active{false};
    double expected_rate{0.0};
};

class DebugVisualizationNode : public rclcpp::Node
{
public:
    DebugVisualizationNode()
    : Node("debug_visualization_node"),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
    {
        // Parameters
        declare_parameter("prediction_horizon", 2.0);
        declare_parameter("diagnostics_rate", 1.0); // Hz
        declare_parameter("marker_publish_rate", 10.0); // Hz

        prediction_horizon_ = get_parameter("prediction_horizon").as_double();
        double diagnostics_rate = get_parameter("diagnostics_rate").as_double();
        double marker_rate = get_parameter("marker_publish_rate").as_double();

        // Initialize Topic Monitors
        setupTopicMonitors();

        // Subscribers
        setupSubscribers();

        // Publishers
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/debug/markers", 10);
        nav_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/debug/navigation_path", 10);
        search_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/debug/search_path", 10);
        diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

        // Timers
        double diag_interval = 1000.0 / diagnostics_rate;
        diagnostics_timer_ = this->create_wall_timer(
            std::chrono::duration<double, std::milli>(diag_interval),
            std::bind(&DebugVisualizationNode::diagnosticsLoop, this));

        double marker_interval = 1000.0 / marker_rate;
        marker_timer_ = this->create_wall_timer(
            std::chrono::duration<double, std::milli>(marker_interval),
            std::bind(&DebugVisualizationNode::markerLoop, this));

        // ── Operator Selection Panel ──────────────────────────────────────────
        // Allows any operator to select a tracked target by setting the
        // `selected_target_id` ROS2 parameter on this node.
        //
        // Usage:
        //   ros2 param set /debug_visualization_node selected_target_id 1
        //
        // This publishes the same messages::msg::SelectedTarget message as
        // the CLI (ros2 topic pub) or target_selection_publisher node, so
        // Mission Manager receives identical messages regardless of source.
        declare_parameter<int>("selected_target_id", 0);
        last_panel_selection_ = 0;

        select_target_client_ = this->create_client<messages::srv::SelectTarget>(
            "/mission/select_target");

        // Poll the parameter at 5 Hz; publish when it changes to a new non-zero value
        selection_panel_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(200),
            std::bind(&DebugVisualizationNode::selectionPanelCallback, this));

        RCLCPP_INFO(this->get_logger(), "Debug Visualization Node initialized.");
        RCLCPP_INFO(this->get_logger(),
            "[Panel] Operator selection panel ready."
            " Use: ros2 param set /debug_visualization_node selected_target_id <ID>");
    }

private:
    // ─────────────────────────────────────────────────────────────────────────
    // Operator Selection Panel callback (5 Hz)
    //
    // Reads the `selected_target_id` ROS2 parameter. When it changes to a new
    // non-zero value, publishes a messages::msg::SelectedTarget on
    // /operator/selected_target — exactly the same message that the CLI or
    // target_selection_publisher would produce.
    //
    // Mission Manager receives the same message regardless of source.
    // ─────────────────────────────────────────────────────────────────────────
    void selectionPanelCallback()
    {
        const int param_val = get_parameter("selected_target_id").as_int();

        if (param_val <= 0 || static_cast<uint32_t>(param_val) == last_panel_selection_) {
            return;  // no change or explicit clear
        }

        const auto new_target_id = static_cast<uint32_t>(param_val);

        // Log current tracked targets for operator situational awareness
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            if (latest_tracks_.targets.empty()) {
                RCLCPP_WARN(get_logger(),
                    "[Panel] No targets currently tracked. "
                    "Selection of target %u may be rejected by Mission Manager.",
                    new_target_id);
            } else {
                std::string ids;
                for (const auto & t : latest_tracks_.targets) {
                    ids += std::to_string(t.target_id) + " ";
                }
                RCLCPP_INFO(get_logger(),
                    "[Panel] Tracked targets: [%s]  Selecting target %u",
                    ids.c_str(), new_target_id);
            }
        }

        if (!select_target_client_->wait_for_service(std::chrono::milliseconds(100))) {
            RCLCPP_WARN(get_logger(), "[Panel] Service /mission/select_target is not available.");
            return;
        }

        auto request = std::make_shared<messages::srv::SelectTarget::Request>();
        request->target_id = new_target_id;

        last_panel_selection_ = new_target_id;

        select_target_client_->async_send_request(
            request,
            [this, new_target_id](rclcpp::Client<messages::srv::SelectTarget>::SharedFuture future) {
                try {
                    auto response = future.get();
                    if (response->success) {
                        RCLCPP_INFO(get_logger(), "[Panel] Successfully selected target ID %u: %s", new_target_id, response->message.c_str());
                    } else {
                        RCLCPP_WARN(get_logger(), "[Panel] Target ID %u selection rejected: %s", new_target_id, response->message.c_str());
                    }
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(get_logger(), "[Panel] Select target service call failed: %s", e.what());
                }
            });
    }

    void setupTopicMonitors()
    {
        topics_["/camera/image"] = {"/camera/image", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 30.0};
        topics_["/detector/annotated_image"] = {"/detector/annotated_image", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 30.0};
        topics_["/targets/detections"] = {"/targets/detections", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 10.0};
        topics_["/targets/tracked"] = {"/targets/tracked", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 10.0};
        topics_["/targets/history"] = {"/targets/history", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 5.0};
        topics_["/mission/state"] = {"/mission/state", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 2.0};
        topics_["/control/search_command"] = {"/control/search_command", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 5.0};
        topics_["/control/follow_command"] = {"/control/follow_command", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 10.0};
        topics_["/vehicle/command"] = {"/vehicle/command", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 10.0};
        topics_["/telemetry/state"] = {"/telemetry/state", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 10.0};
        topics_["/system/events"] = {"/system/events", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 1.0};
        topics_["/system/log"] = {"/system/log", rclcpp::Time(0, 0, RCL_ROS_TIME), 0, 0.0, false, 1.0};
    }

    void setupSubscribers()
    {
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/image", 10, [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                (void)msg; updateTopic("/camera/image");
            });

        annotated_image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/detector/annotated_image", 10, [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                (void)msg; updateTopic("/detector/annotated_image");
            });

        detections_sub_ = this->create_subscription<messages::msg::DetectionArray>(
            "/targets/detections", 10, [this](const messages::msg::DetectionArray::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_detections_ = *msg;
                updateTopic("/targets/detections");
            });

        tracked_targets_sub_ = this->create_subscription<messages::msg::TrackedTargetArray>(
            "/targets/tracked", 10, [this](const messages::msg::TrackedTargetArray::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_tracks_ = *msg;
                updateTopic("/targets/tracked");
            });

        target_history_sub_ = this->create_subscription<messages::msg::TargetHistory>(
            "/targets/history", 10, [this](const messages::msg::TargetHistory::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_history_ = *msg;
                updateTopic("/targets/history");
            });

        selected_target_sub_ = this->create_subscription<messages::msg::SelectedTarget>(
            "/mission/selected_target", 10, [this](const messages::msg::SelectedTarget::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_selected_target_ = *msg;
            });

        mission_state_sub_ = this->create_subscription<messages::msg::MissionState>(
            "/mission/state", 10, [this](const messages::msg::MissionState::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_mission_state_ = *msg;
                updateTopic("/mission/state");
            });

        search_command_sub_ = this->create_subscription<messages::msg::SearchCommand>(
            "/control/search_command", 10, [this](const messages::msg::SearchCommand::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_search_command_ = *msg;
                updateTopic("/control/search_command");
            });

        follow_command_sub_ = this->create_subscription<messages::msg::VelocityCommand>(
            "/control/follow_command", 10, [this](const messages::msg::VelocityCommand::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_follow_command_ = *msg;
                updateTopic("/control/follow_command");
            });

        vehicle_command_sub_ = this->create_subscription<messages::msg::VelocityCommand>(
            "/vehicle/command", 10, [this](const messages::msg::VelocityCommand::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_vehicle_command_ = *msg;
                updateTopic("/vehicle/command");
            });

        telemetry_sub_ = this->create_subscription<px4_interface::msg::TelemetryState>(
            "/telemetry/state", 10, [this](const px4_interface::msg::TelemetryState::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                latest_telemetry_ = *msg;
                updateTopic("/telemetry/state");
            });

        // Health Status monitor subscriptions
        health_detector_sub_ = this->create_subscription<messages::msg::HealthStatus>(
            "/health/detector", 10, [this](const messages::msg::HealthStatus::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                detector_health_ = *msg;
            });

        health_tracker_sub_ = this->create_subscription<messages::msg::HealthStatus>(
            "/health/tracker", 10, [this](const messages::msg::HealthStatus::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                tracker_health_ = *msg;
            });

        // System Log and Event subscriptions to monitor them
        system_events_sub_ = this->create_subscription<messages::msg::SystemEvent>(
            "/system/events", 10, [this](const messages::msg::SystemEvent::SharedPtr msg) {
                (void)msg; updateTopic("/system/events");
            });

        system_log_sub_ = this->create_subscription<messages::msg::SystemLog>(
            "/system/log", 10, [this](const messages::msg::SystemLog::SharedPtr msg) {
                (void)msg; updateTopic("/system/log");
            });
    }

    void updateTopic(const std::string& name)
    {
        std::lock_guard<std::mutex> lock(topic_mutex_);
        auto now_time = this->now();
        auto& monitor = topics_[name];
        
        if (monitor.message_count > 0)
        {
            double dt = (now_time - monitor.last_received_time).seconds();
            if (dt > 0.0)
            {
                // Smooth calculation of frequency
                monitor.current_rate = 0.8 * monitor.current_rate + 0.2 * (1.0 / dt);
            }
        }
        else
        {
            monitor.current_rate = monitor.expected_rate > 0.0 ? monitor.expected_rate : 10.0;
        }

        monitor.last_received_time = now_time;
        monitor.message_count++;
        monitor.active = true;
    }

    void diagnosticsLoop()
    {
        auto now_time = this->now();
        diagnostic_msgs::msg::DiagnosticArray diag_array;
        diag_array.header.stamp = now_time;
        diag_array.header.frame_id = "world";

        std::lock_guard<std::mutex> lock(topic_mutex_);
        
        for (auto& pair : topics_)
        {
            auto& monitor = pair.second;
            diagnostic_msgs::msg::DiagnosticStatus status;
            status.name = "topic." + monitor.name;
            status.hardware_id = "ros2_topics";

            double time_since_last = (now_time - monitor.last_received_time).seconds();
            
            if (monitor.message_count == 0)
            {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
                status.message = "NO MESSAGE RECEIVED YET";
            }
            else if (time_since_last > 5.0)
            {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
                status.message = "TOPIC DEAD (timeout > 5s)";
                monitor.current_rate = 0.0;
            }
            else if (time_since_last > 2.0)
            {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
                status.message = "STALE (timeout > 2s)";
                monitor.current_rate = 0.5 * monitor.current_rate;
            }
            else
            {
                status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
                status.message = "ACTIVE";
            }

            // Key/Value details
            diagnostic_msgs::msg::KeyValue rate_kv;
            rate_kv.key = "Frequency (Hz)";
            std::stringstream rate_ss;
            rate_ss << std::fixed << std::setprecision(2) << monitor.current_rate;
            rate_kv.value = rate_ss.str();
            
            diagnostic_msgs::msg::KeyValue count_kv;
            count_kv.key = "Total Count";
            count_kv.value = std::to_string(monitor.message_count);

            diagnostic_msgs::msg::KeyValue elapsed_kv;
            elapsed_kv.key = "Time Since Last Msg (s)";
            std::stringstream elapsed_ss;
            elapsed_ss << std::fixed << std::setprecision(2) << time_since_last;
            elapsed_kv.value = elapsed_ss.str();

            status.values.push_back(rate_kv);
            status.values.push_back(count_kv);
            status.values.push_back(elapsed_kv);

            diag_array.status.push_back(status);
        }

        // Add overall subsystem health status to diagnostics
        {
            std::lock_guard<std::mutex> data_lock(data_mutex_);
            
            // Detector Health
            diagnostic_msgs::msg::DiagnosticStatus det_status;
            det_status.name = "subsystem.detector";
            det_status.hardware_id = "uav_payload";
            if (detector_health_.alive)
            {
                det_status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
                det_status.message = "ACTIVE";
            }
            else
            {
                det_status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
                det_status.message = "INACTIVE OR DEGRADED";
            }
            
            diagnostic_msgs::msg::KeyValue fps_kv;
            fps_kv.key = "FPS";
            fps_kv.value = std::to_string(detector_health_.fps);
            det_status.values.push_back(fps_kv);

            diagnostic_msgs::msg::KeyValue lat_kv;
            lat_kv.key = "Latency (ms)";
            lat_kv.value = std::to_string(detector_health_.latency_ms);
            det_status.values.push_back(lat_kv);

            diagnostic_msgs::msg::KeyValue err_kv;
            err_kv.key = "Errors";
            err_kv.value = std::to_string(detector_health_.error_count);
            det_status.values.push_back(err_kv);
            
            diag_array.status.push_back(det_status);

            // PX4 Health
            diagnostic_msgs::msg::DiagnosticStatus px4_status;
            px4_status.name = "subsystem.px4";
            px4_status.hardware_id = "pixhawk_fcu";
            px4_status.level = latest_telemetry_.battery_percentage > 0.0 ? 
                               diagnostic_msgs::msg::DiagnosticStatus::OK : 
                               diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            px4_status.message = latest_telemetry_.battery_percentage > 0.0 ? "CONNECTED" : "DISCONNECTED";

            diagnostic_msgs::msg::KeyValue mode_kv;
            mode_kv.key = "Flight Mode";
            mode_kv.value = latest_telemetry_.vehicle_mode;
            px4_status.values.push_back(mode_kv);

            diagnostic_msgs::msg::KeyValue batt_kv;
            batt_kv.key = "Battery %";
            batt_kv.value = std::to_string(latest_telemetry_.battery_percentage * 100.0f);
            px4_status.values.push_back(batt_kv);

            diagnostic_msgs::msg::KeyValue heading_kv;
            heading_kv.key = "Heading (rad)";
            heading_kv.value = std::to_string(latest_telemetry_.heading);
            px4_status.values.push_back(heading_kv);

            diag_array.status.push_back(px4_status);
        }

        diagnostics_pub_->publish(diag_array);
    }

    void markerLoop()
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        auto now_time = this->now();

        visualization_msgs::msg::MarkerArray marker_array;
        int id_counter = 0;

        // 1. Visualize Detections (Raw detections)
        for (const auto& det : latest_detections_.detections)
        {
            if (det.has_position)
            {
                // Target position sphere
                visualization_msgs::msg::Marker sphere_marker;
                sphere_marker.header.stamp = now_time;
                sphere_marker.header.frame_id = "world";
                sphere_marker.ns = "detections";
                sphere_marker.id = id_counter++;
                sphere_marker.type = visualization_msgs::msg::Marker::SPHERE;
                sphere_marker.action = visualization_msgs::msg::Marker::ADD;
                sphere_marker.pose.position = det.position_3d;
                sphere_marker.pose.orientation.w = 1.0;
                sphere_marker.scale.x = 0.5;
                sphere_marker.scale.y = 0.5;
                sphere_marker.scale.z = 0.5;
                sphere_marker.color.r = 1.0f; // Red for raw detections
                sphere_marker.color.g = 0.5f;
                sphere_marker.color.b = 0.0f;
                sphere_marker.color.a = 0.8f;
                sphere_marker.lifetime = rclcpp::Duration::from_seconds(1.0);
                marker_array.markers.push_back(sphere_marker);

                // Label marker
                visualization_msgs::msg::Marker label_marker = sphere_marker;
                label_marker.ns = "detections_labels";
                label_marker.id = id_counter++;
                label_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
                label_marker.pose.position.z += 0.8;
                label_marker.text = det.class_name + " (" + std::to_string(det.confidence).substr(0,4) + ")";
                label_marker.scale.z = 0.3; // Text height
                label_marker.color.r = 1.0f;
                label_marker.color.g = 1.0f;
                label_marker.color.b = 1.0f;
                label_marker.color.a = 1.0f;
                marker_array.markers.push_back(label_marker);
            }
        }

        // 2. Visualize Tracked Targets
        uint32_t selected_track_id = 0U;
        if (latest_selected_target_.valid)
        {
            selected_track_id = latest_selected_target_.target_id;
        }

        for (const auto& track : latest_tracks_.targets)
        {
            if (track.destroyed) continue;

            // 3D bounding box outline (wireframe representation)
            visualization_msgs::msg::Marker box_marker;
            box_marker.header.stamp = now_time;
            box_marker.header.frame_id = "world";
            box_marker.ns = "tracks";
            box_marker.id = track.target_id;
            box_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
            box_marker.action = visualization_msgs::msg::Marker::ADD;
            box_marker.pose.position = track.position;
            
            // Align orientation to velocity vector
            double vel_speed = std::sqrt(track.velocity.x * track.velocity.x + track.velocity.y * track.velocity.y);
            if (vel_speed > 0.1)
            {
                double yaw = std::atan2(track.velocity.y, track.velocity.x);
                box_marker.pose.orientation.z = std::sin(yaw / 2.0);
                box_marker.pose.orientation.w = std::cos(yaw / 2.0);
            }
            else
            {
                box_marker.pose.orientation.w = 1.0;
            }

            // Generate wireframe box lines relative to center (0,0,0)
            double dx = 1.5 / 2.0;
            double dy = 1.5 / 2.0;
            double dz = 1.0 / 2.0;
            geometry_msgs::msg::Point p1, p2, p3, p4, p5, p6, p7, p8;
            p1.x = -dx; p1.y = -dy; p1.z = -dz;
            p2.x = dx;  p2.y = -dy; p2.z = -dz;
            p3.x = dx;  p3.y = dy;  p3.z = -dz;
            p4.x = -dx; p4.y = dy;  p4.z = -dz;
            p5.x = -dx; p5.y = -dy; p5.z = dz;
            p6.x = dx;  p6.y = -dy; p6.z = dz;
            p7.x = dx;  p7.y = dy;  p7.z = dz;
            p8.x = -dx; p8.y = dy;  p8.z = dz;

            // Bottom face
            box_marker.points.push_back(p1); box_marker.points.push_back(p2);
            box_marker.points.push_back(p2); box_marker.points.push_back(p3);
            box_marker.points.push_back(p3); box_marker.points.push_back(p4);
            box_marker.points.push_back(p4); box_marker.points.push_back(p1);
            // Top face
            box_marker.points.push_back(p5); box_marker.points.push_back(p6);
            box_marker.points.push_back(p6); box_marker.points.push_back(p7);
            box_marker.points.push_back(p7); box_marker.points.push_back(p8);
            box_marker.points.push_back(p8); box_marker.points.push_back(p5);
            // Vertical edges
            box_marker.points.push_back(p1); box_marker.points.push_back(p5);
            box_marker.points.push_back(p2); box_marker.points.push_back(p6);
            box_marker.points.push_back(p3); box_marker.points.push_back(p7);
            box_marker.points.push_back(p4); box_marker.points.push_back(p8);

            // Colors & thickness: RED and thick if selected target, GREEN and thin otherwise
            const bool is_selected = (selected_track_id > 0 && track.target_id == selected_track_id);
            if (is_selected)
            {
                box_marker.scale.x = 0.15; // Thicker lines
                box_marker.color.r = 1.0f;
                box_marker.color.g = 0.0f;
                box_marker.color.b = 0.0f; // Red
                box_marker.color.a = 1.0f;
            }
            else
            {
                box_marker.scale.x = 0.05; // Normal lines
                box_marker.color.r = 0.0f;
                box_marker.color.g = 1.0f;
                box_marker.color.b = 0.0f; // Green
                box_marker.color.a = 0.8f;
            }
            box_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
            marker_array.markers.push_back(box_marker);

            // Velocity Arrow Marker
            if (vel_speed > 0.2)
            {
                visualization_msgs::msg::Marker arrow_marker;
                arrow_marker.header.stamp = now_time;
                arrow_marker.header.frame_id = "world";
                arrow_marker.ns = "track_velocities";
                arrow_marker.id = track.target_id;
                arrow_marker.type = visualization_msgs::msg::Marker::ARROW;
                arrow_marker.action = visualization_msgs::msg::Marker::ADD;
                arrow_marker.pose.position = track.position;
                double yaw = std::atan2(track.velocity.y, track.velocity.x);
                arrow_marker.pose.orientation.z = std::sin(yaw / 2.0);
                arrow_marker.pose.orientation.w = std::cos(yaw / 2.0);
                arrow_marker.scale.x = vel_speed * 1.5; // Arrow length proportional to velocity
                arrow_marker.scale.y = 0.15;
                arrow_marker.scale.z = 0.15;
                arrow_marker.color.r = 1.0f;
                arrow_marker.color.g = 1.0f;
                arrow_marker.color.b = 0.0f; // Yellow
                arrow_marker.color.a = 0.9f;
                arrow_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                marker_array.markers.push_back(arrow_marker);
            }

            // Track Label Text
            visualization_msgs::msg::Marker track_label;
            track_label.header.stamp = now_time;
            track_label.header.frame_id = "world";
            track_label.ns = "track_labels";
            track_label.id = track.target_id;
            track_label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            track_label.pose.position = track.position;
            track_label.pose.position.z += 1.2; // text label above bounding box
            
            if (is_selected)
            {
                track_label.text = "SELECTED\nID: " + std::to_string(track.target_id);
                track_label.scale.z = 0.50; // Larger text
                track_label.color.r = 1.0f;
                track_label.color.g = 0.0f;
                track_label.color.b = 0.0f; // Red text
                track_label.color.a = 1.0f;
            }
            else
            {
                std::stringstream ss;
                ss << "ID: " << track.target_id << " [" << track.class_name << "]\n"
                   << "Conf: " << std::fixed << std::setprecision(2) << track.confidence << "\n"
                   << "Age: " << std::fixed << std::setprecision(1) << track.age_seconds << "s";
                track_label.text = ss.str();
                track_label.scale.z = 0.35; // Text size
                track_label.color.r = 1.0f;
                track_label.color.g = 1.0f;
                track_label.color.b = 1.0f; // White text
                track_label.color.a = 1.0f;
            }
            track_label.lifetime = rclcpp::Duration::from_seconds(0.5);
            marker_array.markers.push_back(track_label);
        }

        // 3. Target History Trail (only for the selected target)
        if (latest_history_.target_id > 0 && latest_history_.target_id == selected_track_id && !latest_history_.history.empty())
        {
            visualization_msgs::msg::Marker history_line;
            history_line.header.stamp = now_time;
            history_line.header.frame_id = "world";
            history_line.ns = "target_history";
            history_line.id = latest_history_.target_id;
            history_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
            history_line.action = visualization_msgs::msg::Marker::ADD;
            history_line.scale.x = 0.15; // line width
            history_line.color.r = 1.0f;
            history_line.color.g = 0.0f;
            history_line.color.b = 0.0f; // Red trail
            history_line.color.a = 0.8f;
            history_line.lifetime = rclcpp::Duration::from_seconds(1.0);

            for (const auto& pt : latest_history_.history)
            {
                history_line.points.push_back(pt.position);
            }
            marker_array.markers.push_back(history_line);
        }

        // 4. Target Prediction Marker
        // Generate predicted position based on latest track if moving
        if (latest_history_.target_id > 0 && !latest_history_.history.empty())
        {
            const auto& latest = latest_history_.history.back();
            double speed = std::sqrt(latest.velocity.x * latest.velocity.x + latest.velocity.y * latest.velocity.y);
            if (speed > 0.1)
            {
                visualization_msgs::msg::Marker pred_marker;
                pred_marker.header.stamp = now_time;
                pred_marker.header.frame_id = "world";
                pred_marker.ns = "prediction";
                pred_marker.id = latest_history_.target_id;
                pred_marker.type = visualization_msgs::msg::Marker::SPHERE;
                pred_marker.action = visualization_msgs::msg::Marker::ADD;
                
                // Extrapolated position
                pred_marker.pose.position.x = latest.position.x + latest.velocity.x * prediction_horizon_;
                pred_marker.pose.position.y = latest.position.y + latest.velocity.y * prediction_horizon_;
                pred_marker.pose.position.z = latest.position.z + latest.velocity.z * prediction_horizon_;
                pred_marker.pose.orientation.w = 1.0;

                pred_marker.scale.x = 0.8;
                pred_marker.scale.y = 0.8;
                pred_marker.scale.z = 0.8;
                
                pred_marker.color.r = 0.7f;
                pred_marker.color.g = 0.0f;
                pred_marker.color.b = 0.7f; // Purple
                pred_marker.color.a = 0.6f;
                pred_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                marker_array.markers.push_back(pred_marker);

                // Prediction Text Label
                visualization_msgs::msg::Marker pred_label = pred_marker;
                pred_label.ns = "prediction_labels";
                pred_label.id = latest_history_.target_id;
                pred_label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
                pred_label.pose.position.z += 0.6;
                pred_label.text = "PREDICTED (+" + std::to_string(static_cast<int>(prediction_horizon_)) + "s)";
                pred_label.scale.z = 0.25;
                pred_label.color.r = 1.0f;
                pred_label.color.g = 0.5f;
                pred_label.color.b = 1.0f;
                pred_label.color.a = 1.0f;
                marker_array.markers.push_back(pred_label);
            }
        }

        // 5. Visualize Navigation Goal & Path
        // We get drone current pose from TF
        geometry_msgs::msg::PoseStamped drone_pose;
        drone_pose.header.stamp = now_time;
        drone_pose.header.frame_id = "world";
        bool has_pose = false;

        try
        {
            if (tf_buffer_.canTransform("world", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.01)))
            {
                auto t = tf_buffer_.lookupTransform("world", "base_link", tf2::TimePointZero);
                drone_pose.pose.position.x = t.transform.translation.x;
                drone_pose.pose.position.y = t.transform.translation.y;
                drone_pose.pose.position.z = t.transform.translation.z;
                drone_pose.pose.orientation = t.transform.rotation;
                has_pose = true;

                // Drone visual axes marker
                visualization_msgs::msg::Marker axes_marker;
                axes_marker.header.stamp = now_time;
                axes_marker.header.frame_id = "world";
                axes_marker.ns = "drone_axes";
                axes_marker.id = 0;
                axes_marker.type = visualization_msgs::msg::Marker::ARROW;
                axes_marker.action = visualization_msgs::msg::Marker::ADD;
                axes_marker.pose = drone_pose.pose;
                axes_marker.scale.x = 1.0;
                axes_marker.scale.y = 0.1;
                axes_marker.scale.z = 0.1;
                axes_marker.color.r = 1.0f; // Red axis pointing forward
                axes_marker.color.g = 0.0f;
                axes_marker.color.b = 0.0f;
                axes_marker.color.a = 1.0f;
                axes_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                marker_array.markers.push_back(axes_marker);
            }
        }
        catch (const tf2::TransformException& ex)
        {
            // Fallback: use telemetry position
            drone_pose.pose.position = latest_telemetry_.position;
            // Generate orientation from heading
            drone_pose.pose.orientation.x = 0.0;
            drone_pose.pose.orientation.y = 0.0;
            drone_pose.pose.orientation.z = std::sin(latest_telemetry_.heading / 2.0);
            drone_pose.pose.orientation.w = std::cos(latest_telemetry_.heading / 2.0);
            has_pose = true;
        }

        // Visualize Search Waypoint (current target command)
        bool has_search_command = (latest_mission_state_.current_state == 5); // State 5 = SEARCH
        if (has_search_command && latest_search_command_.lost_target_id > 0)
        {
            // Search target waypoint marker
            visualization_msgs::msg::Marker waypoint_marker;
            waypoint_marker.header.stamp = now_time;
            waypoint_marker.header.frame_id = "world";
            waypoint_marker.ns = "search_waypoint";
            waypoint_marker.id = 0;
            waypoint_marker.type = visualization_msgs::msg::Marker::SPHERE;
            waypoint_marker.action = visualization_msgs::msg::Marker::ADD;
            waypoint_marker.pose.position = latest_search_command_.last_known_position;
            waypoint_marker.pose.orientation.w = 1.0;
            waypoint_marker.scale.x = 0.8;
            waypoint_marker.scale.y = 0.8;
            waypoint_marker.scale.z = 0.8;
            waypoint_marker.color.r = 1.0f;
            waypoint_marker.color.g = 1.0f;
            waypoint_marker.color.b = 0.0f; // Yellow
            waypoint_marker.color.a = 0.8f;
            waypoint_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
            marker_array.markers.push_back(waypoint_marker);

            // Label
            visualization_msgs::msg::Marker waypoint_label = waypoint_marker;
            waypoint_label.ns = "search_waypoint_label";
            waypoint_label.id = 0;
            waypoint_label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            waypoint_label.pose.position.z += 0.8;
            waypoint_label.text = "SEARCH WAYPOINT";
            waypoint_label.scale.z = 0.3;
            waypoint_label.color.r = 1.0f;
            waypoint_label.color.g = 1.0f;
            waypoint_label.color.b = 1.0f;
            waypoint_label.color.a = 1.0f;
            marker_array.markers.push_back(waypoint_label);

            // Draw line from drone to waypoint
            if (has_pose)
            {
                nav_msgs::msg::Path nav_path;
                nav_path.header.stamp = now_time;
                nav_path.header.frame_id = "world";
                
                geometry_msgs::msg::PoseStamped p1 = drone_pose;
                geometry_msgs::msg::PoseStamped p2;
                p2.header.stamp = now_time;
                p2.header.frame_id = "world";
                p2.pose.position = latest_search_command_.last_known_position;
                p2.pose.orientation.w = 1.0;

                nav_path.poses.push_back(p1);
                nav_path.poses.push_back(p2);
                nav_path_pub_->publish(nav_path);
            }

            // Draw Search Pattern Geometry Path
            // We can pre-calculate and draw the circular/spiral pattern shape in a Path msg
            nav_msgs::msg::Path search_path;
            search_path.header.stamp = now_time;
            search_path.header.frame_id = "world";

            double center_x = latest_search_command_.last_known_position.x;
            double center_y = latest_search_command_.last_known_position.y;
            double center_z = latest_search_command_.last_known_position.z;
            double radius = latest_search_command_.search_radius;

            // Draw a circle centered at search center
            for (int i = 0; i <= 36; ++i)
            {
                double angle = i * (2.0 * M_PI / 36.0);
                geometry_msgs::msg::PoseStamped circle_pt;
                circle_pt.header.stamp = now_time;
                circle_pt.header.frame_id = "world";
                circle_pt.pose.position.x = center_x + radius * std::cos(angle);
                circle_pt.pose.position.y = center_y + radius * std::sin(angle);
                circle_pt.pose.position.z = center_z;
                circle_pt.pose.orientation.w = 1.0;
                search_path.poses.push_back(circle_pt);
            }
            search_path_pub_->publish(search_path);
        }

        // Visualize Target Follow Geometry & Debug Markers
        for (const auto& track : latest_tracks_.targets)
        {
            if ((selected_track_id > 0 && track.target_id == selected_track_id) ||
                (latest_selected_target_.valid && track.target_id == latest_selected_target_.target_id))
            {
                if (has_pose)
                {
                    const auto& uav_pos = drone_pose.pose.position;
                    const auto& target_pos = track.position;

                    // 1. Line of Sight Vector (Yellow Line from UAV to Target)
                    visualization_msgs::msg::Marker los_marker;
                    los_marker.header.stamp = now_time;
                    los_marker.header.frame_id = "world";
                    los_marker.ns = "line_of_sight";
                    los_marker.id = 1000;
                    los_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
                    los_marker.action = visualization_msgs::msg::Marker::ADD;
                    los_marker.scale.x = 0.12; // Line width
                    los_marker.color.r = 1.0f;
                    los_marker.color.g = 1.0f;
                    los_marker.color.b = 0.0f; // Yellow
                    los_marker.color.a = 0.9f;
                    los_marker.points.push_back(uav_pos);
                    los_marker.points.push_back(target_pos);
                    los_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                    marker_array.markers.push_back(los_marker);

                    // 2. Geometry calculations: Altitude diff H and desired standoff for 30° angle
                    const double H = std::max(uav_pos.z - target_pos.z, 0.5);
                    const double d_horiz = std::sqrt((uav_pos.x - target_pos.x) * (uav_pos.x - target_pos.x) +
                                                     (uav_pos.y - target_pos.y) * (uav_pos.y - target_pos.y));
                    const double current_viewing_angle_deg = std::atan2(H, std::max(d_horiz, 0.01)) * 180.0 / M_PI;
                    const double desired_viewing_angle_deg = 30.0;
                    const double D_req = H / std::tan(desired_viewing_angle_deg * M_PI / 180.0);

                    // Bearing from target to UAV
                    const double bearing = std::atan2(uav_pos.y - target_pos.y, uav_pos.x - target_pos.x);

                    // Desired Follow Point
                    geometry_msgs::msg::Point desired_follow_pt;
                    desired_follow_pt.x = target_pos.x + D_req * std::cos(bearing);
                    desired_follow_pt.y = target_pos.y + D_req * std::sin(bearing);
                    desired_follow_pt.z = uav_pos.z;

                    // 3. Desired Follow Point Marker (Bright Cyan Sphere & Ring)
                    visualization_msgs::msg::Marker follow_pt_marker;
                    follow_pt_marker.header.stamp = now_time;
                    follow_pt_marker.header.frame_id = "world";
                    follow_pt_marker.ns = "desired_follow_point";
                    follow_pt_marker.id = 1001;
                    follow_pt_marker.type = visualization_msgs::msg::Marker::SPHERE;
                    follow_pt_marker.action = visualization_msgs::msg::Marker::ADD;
                    follow_pt_marker.pose.position = desired_follow_pt;
                    follow_pt_marker.pose.orientation.w = 1.0;
                    follow_pt_marker.scale.x = 0.7;
                    follow_pt_marker.scale.y = 0.7;
                    follow_pt_marker.scale.z = 0.7;
                    follow_pt_marker.color.r = 0.0f;
                    follow_pt_marker.color.g = 1.0f;
                    follow_pt_marker.color.b = 1.0f; // Cyan
                    follow_pt_marker.color.a = 0.9f;
                    follow_pt_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                    marker_array.markers.push_back(follow_pt_marker);

                    // Desired Follow Point Label
                    visualization_msgs::msg::Marker follow_pt_label = follow_pt_marker;
                    follow_pt_label.ns = "desired_follow_point_label";
                    follow_pt_label.id = 1002;
                    follow_pt_label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
                    follow_pt_label.pose.position.z += 0.8;
                    follow_pt_label.text = "DESIRED FOLLOW POINT (30° Geometry)";
                    follow_pt_label.scale.z = 0.35;
                    follow_pt_label.color.r = 0.0f;
                    follow_pt_label.color.g = 1.0f;
                    follow_pt_label.color.b = 1.0f;
                    follow_pt_label.color.a = 1.0f;
                    marker_array.markers.push_back(follow_pt_label);

                    // 4. Current & Desired Viewing Angle Marker (Text at Line of Sight midpoint)
                    visualization_msgs::msg::Marker angle_marker;
                    angle_marker.header.stamp = now_time;
                    angle_marker.header.frame_id = "world";
                    angle_marker.ns = "viewing_angle";
                    angle_marker.id = 1003;
                    angle_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
                    angle_marker.action = visualization_msgs::msg::Marker::ADD;
                    angle_marker.pose.position.x = (uav_pos.x + target_pos.x) * 0.5;
                    angle_marker.pose.position.y = (uav_pos.y + target_pos.y) * 0.5;
                    angle_marker.pose.position.z = (uav_pos.z + target_pos.z) * 0.5 + 0.5;
                    angle_marker.pose.orientation.w = 1.0;

                    std::stringstream angle_ss;
                    angle_ss << "Viewing Angle: " << std::fixed << std::setprecision(1) << current_viewing_angle_deg
                             << "°  [Desired: " << desired_viewing_angle_deg << "°]";
                    angle_marker.text = angle_ss.str();
                    angle_marker.scale.z = 0.45;
                    angle_marker.color.r = 1.0f;
                    angle_marker.color.g = 0.8f;
                    angle_marker.color.b = 0.0f; // Yellow-Orange
                    angle_marker.color.a = 1.0f;
                    angle_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                    marker_array.markers.push_back(angle_marker);

                    // 5. Published Trajectory Setpoints Marker (Velocity vector from UAV)
                    visualization_msgs::msg::Marker trajectory_setpoint_marker;
                    trajectory_setpoint_marker.header.stamp = now_time;
                    trajectory_setpoint_marker.header.frame_id = "world";
                    trajectory_setpoint_marker.ns = "trajectory_setpoints";
                    trajectory_setpoint_marker.id = 1004;
                    trajectory_setpoint_marker.type = visualization_msgs::msg::Marker::ARROW;
                    trajectory_setpoint_marker.action = visualization_msgs::msg::Marker::ADD;
                    trajectory_setpoint_marker.pose.position = uav_pos;

                    // Convert commanded body velocity to world velocity for visualization
                    const double heading = latest_telemetry_.heading;
                    const double vx_world = latest_vehicle_command_.linear_x * std::cos(heading) - latest_vehicle_command_.linear_y * std::sin(heading);
                    const double vy_world = latest_vehicle_command_.linear_x * std::sin(heading) + latest_vehicle_command_.linear_y * std::cos(heading);
                    const double setpoint_speed = std::sqrt(vx_world * vx_world + vy_world * vy_world);

                    if (setpoint_speed > 0.05)
                    {
                        const double setpoint_yaw = std::atan2(vy_world, vx_world);
                        trajectory_setpoint_marker.pose.orientation.z = std::sin(setpoint_yaw / 2.0);
                        trajectory_setpoint_marker.pose.orientation.w = std::cos(setpoint_yaw / 2.0);
                        trajectory_setpoint_marker.scale.x = setpoint_speed * 1.5;
                        trajectory_setpoint_marker.scale.y = 0.15;
                        trajectory_setpoint_marker.scale.z = 0.15;
                        trajectory_setpoint_marker.color.r = 0.0f;
                        trajectory_setpoint_marker.color.g = 1.0f;
                        trajectory_setpoint_marker.color.b = 0.0f; // Green arrow
                        trajectory_setpoint_marker.color.a = 0.9f;
                    }
                    else
                    {
                        trajectory_setpoint_marker.pose.orientation.w = 1.0;
                        trajectory_setpoint_marker.scale.x = 0.2;
                        trajectory_setpoint_marker.scale.y = 0.2;
                        trajectory_setpoint_marker.scale.z = 0.2;
                        trajectory_setpoint_marker.color.r = 0.5f;
                        trajectory_setpoint_marker.color.g = 0.5f;
                        trajectory_setpoint_marker.color.b = 0.5f;
                        trajectory_setpoint_marker.color.a = 0.5f;
                    }
                    trajectory_setpoint_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
                    marker_array.markers.push_back(trajectory_setpoint_marker);

                    // Publish navigation path from UAV to desired follow point
                    nav_msgs::msg::Path follow_path;
                    follow_path.header.stamp = now_time;
                    follow_path.header.frame_id = "world";
                    geometry_msgs::msg::PoseStamped p1 = drone_pose;
                    geometry_msgs::msg::PoseStamped p2;
                    p2.header.stamp = now_time;
                    p2.header.frame_id = "world";
                    p2.pose.position = desired_follow_pt;
                    p2.pose.orientation.w = 1.0;
                    follow_path.poses.push_back(p1);
                    follow_path.poses.push_back(p2);
                    nav_path_pub_->publish(follow_path);
                }
                break;
            }
        }

        // 6. UAV Status Text Marker (Mission State, Telemetry, Battery)
        if (has_pose)
        {
            visualization_msgs::msg::Marker status_marker;
            status_marker.header.stamp = now_time;
            status_marker.header.frame_id = "world";
            status_marker.ns = "uav_status";
            status_marker.id = 9999;
            status_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            status_marker.action = visualization_msgs::msg::Marker::ADD;
            
            // Float the text marker 2.5 meters above the drone for visibility
            status_marker.pose.position = drone_pose.pose.position;
            status_marker.pose.position.z += 2.5;
            status_marker.pose.orientation.w = 1.0;
            
            status_marker.scale.z = 0.45; // Text height
            
            // Bright cyan color for text
            status_marker.color.r = 0.0f;
            status_marker.color.g = 1.0f;
            status_marker.color.b = 0.9f;
            status_marker.color.a = 1.0f;
            
            std::string state_name = "UNKNOWN";
            switch (latest_mission_state_.current_state)
            {
                case 0: state_name = "PATROL"; break;
                case 1: state_name = "DETECT"; break;
                case 2: state_name = "TRACK"; break;
                case 3: state_name = "FOLLOW"; break;
                case 4: state_name = "TARGET_LOST"; break;
                case 5: state_name = "SEARCH"; break;
                case 6: state_name = "REACQUIRE"; break;
                case 7: state_name = "RETURN_TO_PATROL"; break;
            }
            
            std::stringstream ss;
            ss << "=== UAV STATUS ===\n"
               << "State: " << state_name << " (" << latest_mission_state_.current_state << ")\n"
               << "Battery: " << std::fixed << std::setprecision(1) << (latest_telemetry_.battery_percentage * 100.0) << "%\n"
               << "Pos: [" << std::fixed << std::setprecision(1) 
                  << latest_telemetry_.position.x << ", " 
                  << latest_telemetry_.position.y << ", " 
                  << latest_telemetry_.position.z << "]\n"
               << "Heading: " << std::fixed << std::setprecision(2) << latest_telemetry_.heading << " rad\n"
               << "Connection: " << ((latest_telemetry_.battery_percentage > 0.0f) ? "CONNECTED" : "DISCONNECTED");
               
            status_marker.text = ss.str();
            status_marker.lifetime = rclcpp::Duration::from_seconds(0.5);
            
            marker_array.markers.push_back(status_marker);
        }

        marker_pub_->publish(marker_array);
    }

    // ROS handles
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr annotated_image_sub_;
    rclcpp::Subscription<messages::msg::DetectionArray>::SharedPtr detections_sub_;
    rclcpp::Subscription<messages::msg::TrackedTargetArray>::SharedPtr tracked_targets_sub_;
    rclcpp::Subscription<messages::msg::TargetHistory>::SharedPtr target_history_sub_;
    rclcpp::Subscription<messages::msg::MissionState>::SharedPtr mission_state_sub_;
    rclcpp::Subscription<messages::msg::SearchCommand>::SharedPtr search_command_sub_;
    rclcpp::Subscription<messages::msg::VelocityCommand>::SharedPtr follow_command_sub_;
    rclcpp::Subscription<messages::msg::VelocityCommand>::SharedPtr vehicle_command_sub_;
    rclcpp::Subscription<px4_interface::msg::TelemetryState>::SharedPtr telemetry_sub_;

    rclcpp::Subscription<messages::msg::HealthStatus>::SharedPtr health_detector_sub_;
    rclcpp::Subscription<messages::msg::HealthStatus>::SharedPtr health_tracker_sub_;
    rclcpp::Subscription<messages::msg::SelectedTarget>::SharedPtr selected_target_sub_;

    rclcpp::Subscription<messages::msg::SystemEvent>::SharedPtr system_events_sub_;

    // Operator selection panel — calls SelectTarget service
    rclcpp::Client<messages::srv::SelectTarget>::SharedPtr select_target_client_;
    rclcpp::TimerBase::SharedPtr selection_panel_timer_;
    uint32_t last_panel_selection_{0U};  // track last published ID to avoid repeated publishes
    rclcpp::Subscription<messages::msg::SystemLog>::SharedPtr system_log_sub_;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr nav_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr search_path_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;

    rclcpp::TimerBase::SharedPtr diagnostics_timer_;
    rclcpp::TimerBase::SharedPtr marker_timer_;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    // Thread safety
    std::mutex topic_mutex_;
    std::mutex data_mutex_;

    // State Variables
    std::map<std::string, TopicMonitor> topics_;
    double prediction_horizon_{2.0};

    messages::msg::DetectionArray latest_detections_;
    messages::msg::TrackedTargetArray latest_tracks_;
    messages::msg::TargetHistory latest_history_;
    messages::msg::SelectedTarget latest_selected_target_;
    messages::msg::MissionState latest_mission_state_;
    messages::msg::SearchCommand latest_search_command_;
    messages::msg::VelocityCommand latest_follow_command_;
    messages::msg::VelocityCommand latest_vehicle_command_;
    px4_interface::msg::TelemetryState latest_telemetry_;

    messages::msg::HealthStatus detector_health_;
    messages::msg::HealthStatus tracker_health_;
};

} // namespace debug_interface

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<debug_interface::DebugVisualizationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
