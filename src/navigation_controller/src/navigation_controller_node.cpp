#include "navigation_controller/navigation_controller_node.hpp"
#include <cmath>
#include <algorithm>

namespace navigation_controller
{

NavigationControllerNode::NavigationControllerNode()
: Node("navigation_controller_node"),
  visibility_controller_(),
  image_centering_controller_(),
  distance_controller_(),
  search_controller_(),
  safety_manager_(),
  command_limiter_()
{
    // Declare parameters with defaults
    declare_parameter("publish_rate", 20.0);
    declare_parameter("follow_distance", 28.0);
    declare_parameter("max_velocity", 5.0);
    declare_parameter("max_yaw_rate", 0.35);
    declare_parameter("search_yaw_rate", 0.2);
    declare_parameter("follow_gain", 0.5);
    declare_parameter("yaw_gain", 0.5);
    declare_parameter("hover_altitude", 10.0);

    // Standoff Follow & Safety Parameters (ISSUE 3 & 4 & 6)
    declare_parameter("desired_follow_distance", 15.0);
    declare_parameter("minimum_distance", 10.0);
    declare_parameter("maximum_distance", 30.0);
    declare_parameter("max_forward_speed", 5.0);
    declare_parameter("max_lateral_speed", 3.0);
    declare_parameter("max_vertical_speed", 2.0);
    declare_parameter("distance_tolerance", 1.0);
    declare_parameter("recovery_timeout", 5.0);
    declare_parameter("kp_distance", 0.5);
    declare_parameter("kd_distance", 0.1);
    declare_parameter("kp_lateral", 0.5);
    declare_parameter("kp_yaw", 0.5);
    declare_parameter("kp_vertical", 0.05);
    declare_parameter("min_altitude", 2.0);
    declare_parameter("max_altitude", 25.0);
    declare_parameter("center_threshold", 15.0);
    declare_parameter("kp_yaw_image", 0.005);
    declare_parameter("minimum_confidence", 0.35);
    declare_parameter("validation_follow_mode", false);
    declare_parameter("min_radius", 5.0);
    declare_parameter("max_radius", 50.0);
    declare_parameter("desired_view_angle_deg", 30.0);
    declare_parameter("camera.fx", 270.0);
    declare_parameter("camera.fy", 270.0);
    declare_parameter("camera.cx", 320.0);
    declare_parameter("camera.cy", 240.0);

    // Retrieve parameter values
    publish_rate_ = get_parameter("publish_rate").as_double();
    follow_distance_ = get_parameter("follow_distance").as_double();
    max_velocity_ = get_parameter("max_velocity").as_double();
    max_yaw_rate_ = get_parameter("max_yaw_rate").as_double();
    search_yaw_rate_ = get_parameter("search_yaw_rate").as_double();
    follow_gain_ = get_parameter("follow_gain").as_double();
    yaw_gain_ = get_parameter("yaw_gain").as_double();
    hover_altitude_ = get_parameter("hover_altitude").as_double();

    desired_follow_distance_ = get_parameter("desired_follow_distance").as_double();
    minimum_distance_ = get_parameter("minimum_distance").as_double();
    maximum_distance_ = get_parameter("maximum_distance").as_double();
    max_forward_speed_ = get_parameter("max_forward_speed").as_double();
    max_lateral_speed_ = get_parameter("max_lateral_speed").as_double();
    max_vertical_speed_ = get_parameter("max_vertical_speed").as_double();
    distance_tolerance_ = get_parameter("distance_tolerance").as_double();
    recovery_timeout_ = get_parameter("recovery_timeout").as_double();
    kp_distance_ = get_parameter("kp_distance").as_double();
    kd_distance_ = get_parameter("kd_distance").as_double();
    kp_lateral_ = get_parameter("kp_lateral").as_double();
    kp_yaw_ = get_parameter("kp_yaw").as_double();
    kp_vertical_ = get_parameter("kp_vertical").as_double();
    min_altitude_ = get_parameter("min_altitude").as_double();
    max_altitude_ = get_parameter("max_altitude").as_double();
    center_threshold_ = get_parameter("center_threshold").as_double();
    kp_yaw_image_ = get_parameter("kp_yaw_image").as_double();
    minimum_confidence_ = get_parameter("minimum_confidence").as_double();
    validation_follow_mode_ = get_parameter("validation_follow_mode").as_bool();
    min_radius_ = get_parameter("min_radius").as_double();
    max_radius_ = get_parameter("max_radius").as_double();
    desired_view_angle_deg_ = get_parameter("desired_view_angle_deg").as_double();
    camera_fx_ = get_parameter("camera.fx").as_double();
    camera_fy_ = get_parameter("camera.fy").as_double();
    camera_cx_ = get_parameter("camera.cx").as_double();
    camera_cy_ = get_parameter("camera.cy").as_double();

    // Initialize managers
    event_manager_ = std::make_unique<EventManager>(this);
    log_manager_ = std::make_unique<LogManager>(this);
    health_manager_ = std::make_unique<HealthManager>(this);

    // Validate parameters
    try
    {
        validateParams();
    }
    catch (const std::invalid_argument& ex)
    {
        log_manager_->logError("Parameter validation failed during node initialization: " + std::string(ex.what()));
        throw;
    }

    command_limiter_.init(max_velocity_, 2.0, max_yaw_rate_); // Max acceleration set to 2.0 m/s^2

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Subscriptions
    mission_state_sub_ = create_subscription<messages::msg::MissionState>(
        "/mission/state", 10,
        std::bind(&NavigationControllerNode::missionStateCallback, this, std::placeholders::_1));

    selected_target_sub_ = create_subscription<messages::msg::SelectedTarget>(
        "/mission/selected_target", 10,
        std::bind(&NavigationControllerNode::selectedTargetCallback, this, std::placeholders::_1));

    tracked_targets_sub_ = create_subscription<messages::msg::TrackedTargetArray>(
        "/targets/tracked", 10,
        std::bind(&NavigationControllerNode::trackedTargetsCallback, this, std::placeholders::_1));

    follow_command_sub_ = create_subscription<messages::msg::VelocityCommand>(
        "/control/follow_command", 10,
        std::bind(&NavigationControllerNode::followCommandCallback, this, std::placeholders::_1));

    search_command_sub_ = create_subscription<messages::msg::SearchCommand>(
        "/control/search_command", 10,
        std::bind(&NavigationControllerNode::searchCommandCallback, this, std::placeholders::_1));

    // Publishers
    vehicle_command_pub_ = create_publisher<messages::msg::VelocityCommand>(
        "/vehicle/command", 10);

    // Timers
    int control_period_ms = static_cast<int>(1000.0 / publish_rate_);
    control_timer_ = create_wall_timer(
        std::chrono::milliseconds(control_period_ms),
        std::bind(&NavigationControllerNode::controlLoop, this));

    health_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this]()
        {
            if (health_manager_)
            {
                health_manager_->publishHealth();
                health_manager_->publishHeartbeat();
            }
        });

    log_manager_->logInfo("Navigation Controller Node successfully initialized");
}

NavigationControllerNode::~NavigationControllerNode()
{
}

void NavigationControllerNode::validateParams()
{
    if (publish_rate_ <= 0.0) throw std::invalid_argument("publish_rate must be greater than 0");
    if (follow_distance_ <= 0.0) throw std::invalid_argument("follow_distance must be greater than 0");
    if (max_velocity_ <= 0.0) throw std::invalid_argument("max_velocity must be greater than 0");
    if (max_yaw_rate_ <= 0.0) throw std::invalid_argument("max_yaw_rate must be greater than 0");
    if (search_yaw_rate_ < 0.0) throw std::invalid_argument("search_yaw_rate must be non-negative");
    if (follow_gain_ <= 0.0) throw std::invalid_argument("follow_gain must be greater than 0");
    if (yaw_gain_ <= 0.0) throw std::invalid_argument("yaw_gain must be greater than 0");
    if (hover_altitude_ <= 0.0) throw std::invalid_argument("hover_altitude must be greater than 0");

    if (desired_follow_distance_ <= 0.0) throw std::invalid_argument("desired_follow_distance must be greater than 0");
    if (minimum_distance_ <= 0.0 || minimum_distance_ >= desired_follow_distance_) {
        throw std::invalid_argument("minimum_distance must be positive and less than desired_follow_distance");
    }
    if (maximum_distance_ <= desired_follow_distance_) {
        throw std::invalid_argument("maximum_distance must be greater than desired_follow_distance");
    }
    if (max_forward_speed_ <= 0.0) throw std::invalid_argument("max_forward_speed must be greater than 0");
    if (max_lateral_speed_ <= 0.0) throw std::invalid_argument("max_lateral_speed must be greater than 0");
    if (max_vertical_speed_ <= 0.0) throw std::invalid_argument("max_vertical_speed must be greater than 0");
    if (distance_tolerance_ < 0.0) throw std::invalid_argument("distance_tolerance must be non-negative");
    if (recovery_timeout_ < 0.0) throw std::invalid_argument("recovery_timeout must be non-negative");
    if (center_threshold_ <= 0.0) throw std::invalid_argument("center_threshold must be greater than 0");
    if (kp_yaw_image_ <= 0.0) throw std::invalid_argument("kp_yaw_image must be greater than 0");
}

void NavigationControllerNode::missionStateCallback(const messages::msg::MissionState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    mission_state_ = *msg;
    mission_state_received_ = true;
}

void NavigationControllerNode::selectedTargetCallback(const messages::msg::SelectedTarget::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    selected_target_ = *msg;
    selected_target_received_ = true;
}

void NavigationControllerNode::trackedTargetsCallback(const messages::msg::TrackedTargetArray::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    tracked_targets_ = *msg;
    tracked_targets_received_ = true;
}

void NavigationControllerNode::followCommandCallback(const messages::msg::VelocityCommand::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_follow_command_ = *msg;
    last_follow_command_time_ = now();
}

void NavigationControllerNode::searchCommandCallback(const messages::msg::SearchCommand::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_search_command_ = *msg;
    last_search_command_time_ = now();
}

void NavigationControllerNode::controlLoop()
{
    rclcpp::Time current_time = now();

    // 1. Thread-safe snapshot of input states
    messages::msg::MissionState active_mission_state;
    messages::msg::SelectedTarget active_selected_target;
    messages::msg::TrackedTargetArray active_tracked_targets;
    bool has_mission_state = false;
    bool has_selected_target = false;
    bool has_tracked_targets = false;

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (mission_state_received_)
        {
            active_mission_state = mission_state_;
            has_mission_state = true;
        }
        if (selected_target_received_)
        {
            active_selected_target = selected_target_;
            has_selected_target = true;
        }
        if (tracked_targets_received_)
        {
            active_tracked_targets = tracked_targets_;
            has_tracked_targets = true;
        }
    }

    if (!has_mission_state)
    {
        return;
    }

    // 2. Obtain Drone Pose via TF
    double drone_x = 0.0;
    double drone_y = 0.0;
    double drone_z = 0.0;
    bool tf_ok = false;
    try
    {
        if (tf_buffer_->canTransform("world", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.1)))
        {
            auto tf_msg = tf_buffer_->lookupTransform("world", "base_link", tf2::TimePointZero);
            drone_x = tf_msg.transform.translation.x;
            drone_y = tf_msg.transform.translation.y;
            drone_z = tf_msg.transform.translation.z;
            tf_ok = true;
        }
    }
    catch (const tf2::TransformException& ex)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Drone TF lookup failed: %s", ex.what());
    }

    bool target_selected = (has_selected_target && active_selected_target.valid && active_selected_target.target_id > 0);
    bool target_visible = false;
    bool target_valid_for_control = false;
    double error_x = 0.0;
    double error_y = 0.0;
    (void)error_x;
    (void)error_y;
    double target_distance = -1.0;
    geometry_msgs::msg::Point target_rel_body;
    geometry_msgs::msg::Point target_rel_cam;
    uint32_t current_selected_id = 0;
    bool found_target = false;
    messages::msg::TrackedTarget matched_target;
    bool target_genuinely_lost = true;

    if (target_selected)
    {
        current_selected_id = active_selected_target.target_id;
        
        if (current_selected_id != last_selected_target_id_)
        {
            last_selected_target_id_ = current_selected_id;
            is_stopped_at_standoff_ = false;
            distance_controller_.reset();
        }

        if (has_tracked_targets)
        {
            for (const auto& target : active_tracked_targets.targets)
            {
                if (target.target_id == current_selected_id)
                {
                    matched_target = target;
                    if (target.consecutive_misses <= 10)
                    {
                        target_visible = true;
                    }
                    found_target = true;
                    break;
                }
            }
        }

        if (target_visible && found_target)
        {
            error_x = (matched_target.bbox_center_x - 0.5) * 640.0;
            error_y = (matched_target.bbox_center_y - 0.5) * 480.0;

            if (tf_ok)
            {
                geometry_msgs::msg::PointStamped world_pt;
                world_pt.header.stamp = active_tracked_targets.header.stamp;
                world_pt.header.frame_id = "world";
                world_pt.point = matched_target.position;

                try
                {
                    if (tf_buffer_->canTransform("base_link", "world", tf2_ros::fromMsg(world_pt.header.stamp), tf2::durationFromSec(0.5)))
                    {
                        auto body_pt = tf_buffer_->transform(world_pt, "base_link");
                        target_rel_body = body_pt.point;

                        // Horizontal ground-plane distance: D_horizontal = sqrt(dx^2 + dy^2)
                        // Strictly 2D horizontal distance, altitude is NOT included.
                        const double dx_world = drone_x - matched_target.position.x;
                        const double dy_world = drone_y - matched_target.position.y;
                        target_distance = std::sqrt(dx_world * dx_world + dy_world * dy_world);

                        if (tf_buffer_->canTransform("camera_color_optical_frame", "world", tf2::TimePointZero, tf2::durationFromSec(0.5)))
                        {
                            auto cam_pt = tf_buffer_->transform(world_pt, "camera_color_optical_frame");
                            target_rel_cam = cam_pt.point;
                            target_valid_for_control = true;

                            if (matched_target.consecutive_misses > 0 && target_rel_cam.z > 0.1)
                            {
                                error_x = camera_fx_ * (target_rel_cam.x / target_rel_cam.z);
                                error_y = camera_fy_ * (target_rel_cam.y / target_rel_cam.z);
                            }
                        }
                    }
                }
                catch (const tf2::TransformException& ex)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Target coordinate transformation failed: %s", ex.what());
                }
            }
        }

        if (target_visible && target_valid_for_control)
        {
            if (!target_currently_acquired_ || current_selected_id != last_selected_target_id_)
            {
                log_manager_->logInfo("Target acquired: ID " + std::to_string(current_selected_id));
                target_currently_acquired_ = true;
                last_selected_target_id_ = current_selected_id;
            }
        }
        else
        {
            if (target_currently_acquired_)
            {
                log_manager_->logWarning("Target lost: ID " + std::to_string(last_selected_target_id_));
                target_currently_acquired_ = false;
            }
        }
        target_genuinely_lost = (!found_target || !target_visible || !target_valid_for_control);
    }
    else
    {
        if (target_currently_acquired_)
        {
            log_manager_->logWarning("Target lost: ID " + std::to_string(last_selected_target_id_));
            target_currently_acquired_ = false;
        }
    }

    // 3. Compute dt
    double dt = 0.0;
    if (!first_control_loop_)
    {
        dt = (current_time - last_control_time_).seconds();
    }
    else
    {
        first_control_loop_ = false;
    }
    last_control_time_ = current_time;

    // 4. Generate commanded velocity command
    messages::msg::VelocityCommand resolved_cmd;
    resolved_cmd.header.stamp = current_time;
    resolved_cmd.header.frame_id = "base_link";
    resolved_cmd.interface_version = 1;

    resolved_cmd.linear_x = 0.0f;
    resolved_cmd.linear_y = 0.0f;
    resolved_cmd.linear_z = 0.0f;
    resolved_cmd.angular_roll = 0.0f;
    resolved_cmd.angular_pitch = 0.0f;
    resolved_cmd.angular_yaw = 0.0f;

    bool is_tracking = (active_mission_state.current_state == 2 && target_selected);
    bool is_searching = (active_mission_state.current_state == 5);

    std::string active_controller = "None";
    bool translation_enabled = false;
    (void)translation_enabled;
    std::string reason_translation_disabled = "Not tracking";

    double cmd_vx = 0.0;
    double cmd_vy = 0.0;
    double cmd_vz = 0.0;
    double cmd_yaw_rate = 0.0;

    if (is_searching)
    {
        messages::msg::SearchCommand search_cmd;
        bool search_cmd_valid = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            search_cmd = latest_search_command_;
            if (last_search_command_time_.nanoseconds() > 0 &&
                (now() - last_search_command_time_).seconds() < 2.0)
            {
                search_cmd_valid = true;
            }
        }

        if (search_cmd_valid && tf_ok)
        {
            geometry_msgs::msg::PointStamped world_pt;
            world_pt.header.stamp = search_cmd.header.stamp;
            world_pt.header.frame_id = "world";
            world_pt.point = search_cmd.last_known_position;

            try
            {
                if (tf_buffer_->canTransform("base_link", "world", tf2::TimePointZero, tf2::durationFromSec(0.2)))
                {
                    auto body_pt = tf_buffer_->transform(world_pt, "base_link");
                    double err_x_body = body_pt.point.x;
                    double err_y_body = body_pt.point.y;
                    
                    cmd_vx = kp_distance_ * err_x_body;
                    cmd_vy = kp_lateral_ * err_y_body;
                    
                    double error_altitude = hover_altitude_ - drone_z;
                    cmd_vz = 0.5 * error_altitude;
                    cmd_yaw_rate = search_yaw_rate_;
                    
                    active_controller = "Search Command Tracker";
                    translation_enabled = true;
                    reason_translation_disabled = "";
                }
                else
                {
                    search_cmd_valid = false;
                }
            }
            catch (const tf2::TransformException& ex)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Search command transform failed: %s. Falling back to local search.", ex.what());
                search_cmd_valid = false;
            }
        }

        if (!search_cmd_valid)
        {
            active_controller = "Local Hover Search";
            translation_enabled = false;
            reason_translation_disabled = "No active search command or TF lookup failed";

            search_controller_.setParameters(search_yaw_rate_);
            search_controller_.compute(drone_z, hover_altitude_, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate);
        }

        if (last_event_state_ != "SEARCH")
        {
            event_manager_->publishEvent(4, 0, "Search started");
            log_manager_->logInfo("Search started");
            last_event_state_ = "SEARCH";
        }
    }
    else if (is_tracking)
    {
        // Check if we have a valid follow command from the follow controller node
        messages::msg::VelocityCommand follow_cmd;
        bool follow_cmd_valid = false;
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            follow_cmd = latest_follow_command_;
            if (last_follow_command_time_.nanoseconds() > 0 &&
                (now() - last_follow_command_time_).seconds() < 1.0)
            {
                follow_cmd_valid = true;
            }
        }

        if (follow_cmd_valid)
        {
            cmd_vx = follow_cmd.linear_x;
            cmd_vy = follow_cmd.linear_y;
            cmd_vz = follow_cmd.linear_z;
            cmd_yaw_rate = follow_cmd.angular_yaw;
            
            translation_enabled = true;
            reason_translation_disabled = "";
            active_controller = "Follow Controller Node";

            // -------------------------------------------------------------
            // DISTANCE-BASED STANDOFF STOPPING & HYSTERESIS (ISSUE 3, 4, 6)
            // -------------------------------------------------------------
            if (found_target && target_distance > 0.0)
            {
                if (target_distance <= minimum_distance_)
                {
                    // HARD RETREAT SAFETY BOUNDARY
                    active_controller = "Safety Arbiter: Minimum Distance Hard Retreat";
                    is_stopped_at_standoff_ = false;
                    double retreat_speed = 1.5; // m/s retreat speed
                    if (target_distance > 0.05)
                    {
                        // Command velocity directly AWAY from target in body frame
                        cmd_vx = -retreat_speed * (target_rel_body.x / target_distance);
                        cmd_vy = -retreat_speed * (target_rel_body.y / target_distance);
                    }
                    else
                    {
                        cmd_vx = -retreat_speed;
                        cmd_vy = 0.0;
                    }
                    log_manager_->logWarning("SAFETY OVERRIDE: Distance to target " + std::to_string(target_distance) +
                        "m <= minimum_distance " + std::to_string(minimum_distance_) + "m! Forcing hard retreat.");
                }
                else
                {
                    // Standoff stopping with hysteresis:
                    // Stop when reaching or inside desired_follow_distance_
                    if (target_distance <= desired_follow_distance_)
                    {
                        is_stopped_at_standoff_ = true;
                    }
                    // Resume approach only when target distance increases beyond desired_follow_distance_ + resume_margin_
                    else if (target_distance > desired_follow_distance_ + resume_margin_)
                    {
                        is_stopped_at_standoff_ = false;
                    }

                    if (is_stopped_at_standoff_)
                    {
                        // Completely halt horizontal movement at standoff (zero approach & lateral translation)
                        cmd_vx = 0.0;
                        cmd_vy = 0.0;
                        active_controller = "Standoff Hold (Stopped)";
                    }
                }

                // Periodic telemetry logging (requested format)
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                    "target_distance=%.1f m, standoff=%.1f m, command=%s",
                    target_distance, desired_follow_distance_,
                    is_stopped_at_standoff_ ? "STOP" : "APPROACH");
            }
            
            if (last_event_state_ != "APPROACH")
            {
                event_manager_->publishEvent(101, current_selected_id, "Approach started");
                log_manager_->logInfo("Approach started for target ID " + std::to_string(current_selected_id) + " using Follow Controller");
                last_event_state_ = "APPROACH";
            }
        }
        else
        {
            // Fallback locally if follow command is not valid / timed out
            if (target_genuinely_lost)
            {
                if (validation_follow_mode_)
                {
                    cmd_vx = 0.0;
                    cmd_vy = 0.0;
                    cmd_yaw_rate = 0.0;
                    double error_altitude = hover_altitude_ - drone_z;
                    cmd_vz = 0.5 * error_altitude;

                    active_controller = "Hover (Target Lost)";
                    translation_enabled = false;
                    reason_translation_disabled = "Target lost in validation follow mode";
                }
                else
                {
                    active_controller = "Visibility Controller";
                    visibility_controller_.compute(search_yaw_rate_, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate);

                    translation_enabled = false;
                    reason_translation_disabled = (!found_target) ? "Target ID not found" : ((!target_visible) ? "Target not visible" : "Target transform unavailable");

                    if (last_event_state_ != "LOST_TARGET")
                    {
                        event_manager_->publishEvent(4, current_selected_id, "Lost target search started");
                        log_manager_->logInfo("Lost target search started");
                        last_event_state_ = "LOST_TARGET";
                    }
                }
            }
            else
            {
                if (validation_follow_mode_)
                {
                    double current_alt_above_target = std::max(drone_z - matched_target.position.z, 1.0);
                    double view_rad = desired_view_angle_deg_ * M_PI / 180.0;
                    double desired_radius = current_alt_above_target / std::tan(view_rad);
                    desired_radius = std::max(min_radius_, std::min(max_radius_, desired_radius));

                    if (target_distance > 0.01)
                    {
                        double err_x_body = target_rel_body.x * (1.0 - desired_radius / target_distance);
                        double err_y_body = target_rel_body.y * (1.0 - desired_radius / target_distance);
                        cmd_vx = kp_distance_ * err_x_body;
                        cmd_vy = kp_distance_ * err_y_body;
                    }
                    else
                    {
                        cmd_vx = -kp_distance_ * desired_radius;
                        cmd_vy = 0.0;
                    }
                    cmd_vz = 0.5 * (hover_altitude_ - drone_z);
                    cmd_yaw_rate = 0.0;

                    active_controller = "Direct Follow (Top-Down)";
                    translation_enabled = true;
                    reason_translation_disabled = "";

                    if (last_event_state_ != "APPROACH")
                    {
                        event_manager_->publishEvent(101, current_selected_id, "Approach started");
                        log_manager_->logInfo("Approach started for target ID " + std::to_string(current_selected_id) + " using top-down horizontal tracking");
                        last_event_state_ = "APPROACH";
                    }
                }
                else
                {
                    cmd_vx = 0.0;
                    cmd_vy = 0.0;
                    cmd_vz = 0.0;
                    cmd_yaw_rate = 0.0;
                    
                    translation_enabled = false;
                    reason_translation_disabled = "Follow controller command timed out or unavailable";
                    active_controller = "Hover (No Follow Command)";
                }
            }
        }
    }
    else
    {
        // IDLE / PATROL
        active_controller = "None";
        translation_enabled = false;
        reason_translation_disabled = "Mission state is IDLE/PATROL";

        cmd_vx = 0.0;
        cmd_vy = 0.0;
        if (validation_follow_mode_ || drone_z > 1.0)
        {
            double error_altitude = hover_altitude_ - drone_z;
            cmd_vz = 0.5 * error_altitude;
        }
        else
        {
            cmd_vz = 0.0;
        }
        cmd_yaw_rate = 0.0;

        if (last_event_state_ != "IDLE")
        {
            event_manager_->publishEvent(104, 0, "Navigation stopped");
            log_manager_->logInfo("Navigation stopped / idle");
            last_event_state_ = "IDLE";
        }
    }

    // Altitude boundary enforcement (safety floor and ceiling)
    if (tf_ok)
    {
        if (drone_z <= min_altitude_ && cmd_vz < 0.0)
        {
            cmd_vz = 0.0;
        }
        else if (drone_z >= max_altitude_ && cmd_vz > 0.0)
        {
            cmd_vz = 0.0;
        }
    }

    // Clamp velocity commands to configured limits (ISSUE 5)
    cmd_vx = std::clamp(cmd_vx, -max_forward_speed_, max_forward_speed_);
    cmd_vy = std::clamp(cmd_vy, -max_lateral_speed_, max_lateral_speed_);
    cmd_vz = std::clamp(cmd_vz, -max_vertical_speed_, max_vertical_speed_);
    cmd_yaw_rate = std::clamp(cmd_yaw_rate, -max_yaw_rate_, max_yaw_rate_);

    resolved_cmd.linear_x = cmd_vx;
    resolved_cmd.linear_y = cmd_vy;
    resolved_cmd.linear_z = cmd_vz;
    resolved_cmd.angular_yaw = cmd_yaw_rate;

    // 5. Safety Validation (NaN/infinity checks)
    messages::msg::VelocityCommand sanitized_cmd;
    bool is_safe = safety_manager_.validateCommand(resolved_cmd, sanitized_cmd);
    if (!is_safe)
    {
        log_manager_->logWarning("Invalid command (NaN/infinity) detected in control loop! Sanitizing to zero velocities.");
    }

    // 6. Command Limiting (velocities, accelerations, yaw rate)
    messages::msg::VelocityCommand limited_cmd = command_limiter_.limit(sanitized_cmd, previous_output_cmd_, dt);
    
    // Set timestamp and publish
    limited_cmd.header.stamp = current_time;
    vehicle_command_pub_->publish(limited_cmd);

    // Save previous command for rate limiting
    previous_output_cmd_ = limited_cmd;

    // Print active controller ownership transitions
    if (active_controller != last_active_controller_)
    {
        if (active_controller == "Visibility Controller")
        {
            RCLCPP_INFO(get_logger(), "Visibility Controller Active");
        }
        else if (active_controller == "Image Centering Controller")
        {
            RCLCPP_INFO(get_logger(), "Image Controller Active");
        }
        else if (active_controller == "Distance Controller")
        {
            RCLCPP_INFO(get_logger(), "Distance Controller Active");
        }
        last_active_controller_ = active_controller;
    }
}

} // namespace navigation_controller

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<navigation_controller::NavigationControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
