#include "follow_controller/follow_controller_node.hpp"
#include <cmath>

namespace follow_controller
{

// ---------------------------------------------------------------------------
// Static helper
// ---------------------------------------------------------------------------

double FollowControllerNode::computeDesiredAltitude(
    double standoff_dist, double view_angle_deg)
{
    const double angle_rad = view_angle_deg * M_PI / 180.0;
    return standoff_dist * std::tan(angle_rad);
}

void FollowControllerNode::transitionTo(GuidanceState new_state, const std::string& reason)
{
    if (guidance_state_ == new_state) return;
    
    std::string old_state_str = stateToString(guidance_state_);
    std::string new_state_str = stateToString(new_state);
    
    RCLCPP_INFO(get_logger(), "[Guidance State Machine] Transition: %s -> %s | Reason: %s",
                old_state_str.c_str(), new_state_str.c_str(), reason.c_str());
                
    guidance_state_ = new_state;
    velocity_controller_.reset();
}

std::string FollowControllerNode::stateToString(GuidanceState state)
{
    switch (state)
    {
        case GuidanceState::IDLE: return "IDLE";
        case GuidanceState::SEARCH: return "SEARCH";
        case GuidanceState::TARGET_SELECTED: return "TARGET_SELECTED";
        case GuidanceState::APPROACH: return "APPROACH";
        case GuidanceState::HOLD_STANDOFF: return "HOLD_STANDOFF";
        case GuidanceState::REPOSITION: return "REPOSITION";
        case GuidanceState::TRACK_MOVING_TARGET: return "TRACK_MOVING_TARGET";
        case GuidanceState::TARGET_LOST: return "TARGET_LOST";
        default: return "UNKNOWN";
    }
}

// ---------------------------------------------------------------------------
// Constructor
// ---------------------------------------------------------------------------

FollowControllerNode::FollowControllerNode()
: Node("follow_controller_node"),
  geometry_manager_(this)
{
    declare_parameter("kp", 0.5);
    declare_parameter("ki", 0.0);
    declare_parameter("kd", 0.1);
    declare_parameter("max_velocity", 5.0);
    declare_parameter("max_yaw_rate", 1.0);

    // Stand-off and viewing angle
    declare_parameter("desired_standoff_distance", 15.0);
    declare_parameter("desired_view_angle_deg", 30.0);
    declare_parameter("side_offset_angle_deg", 0.0);

    // Visual centering parameters
    declare_parameter("kp_yaw_image", 0.005);
    declare_parameter("yaw_deadband_outer", 30.0);
    declare_parameter("yaw_deadband_inner", 15.0);
    declare_parameter("yaw_smooth_factor", 0.15);
    declare_parameter("kp_vy_image", 0.005);
    declare_parameter("kp_vz_image", 0.005);
    declare_parameter("deadband_x", 30.0);
    declare_parameter("deadband_y", 30.0);
    declare_parameter("vel_smooth_factor", 0.15);

    // Filter & Trajectory parameters
    declare_parameter("target_pos_alpha", 0.25);
    declare_parameter("target_vel_alpha", 0.20);
    declare_parameter("pos_jitter_deadband", 0.15);
    declare_parameter("pixel_jitter_deadband", 5.0);
    declare_parameter("trajectory_wn", 2.0);
    declare_parameter("trajectory_zeta", 1.0);
    declare_parameter("min_radius", 5.0);
    declare_parameter("max_radius", 50.0);

    // Follow mode parameters
    declare_parameter("follow_mode", "follow");
    declare_parameter("approach_speed", 2.0);
    declare_parameter("approach_threshold", 1.5);
    declare_parameter("recovery_timeout", 5.0);
    declare_parameter("max_consecutive_misses_before_recovery", 10);
    declare_parameter("target_acquisition_grace_period", 1.5);

    kp_ = get_parameter("kp").as_double();
    ki_ = get_parameter("ki").as_double();
    kd_ = get_parameter("kd").as_double();
    max_velocity_ = get_parameter("max_velocity").as_double();
    max_yaw_rate_ = get_parameter("max_yaw_rate").as_double();
    desired_standoff_distance_ = get_parameter("desired_standoff_distance").as_double();
    desired_view_angle_deg_ = get_parameter("desired_view_angle_deg").as_double();
    kp_yaw_image_ = get_parameter("kp_yaw_image").as_double();
    yaw_deadband_outer_ = get_parameter("yaw_deadband_outer").as_double();
    yaw_deadband_inner_ = get_parameter("yaw_deadband_inner").as_double();
    yaw_smooth_factor_ = get_parameter("yaw_smooth_factor").as_double();
    kp_vy_image_ = get_parameter("kp_vy_image").as_double();
    kp_vz_image_ = get_parameter("kp_vz_image").as_double();
    deadband_x_ = get_parameter("deadband_x").as_double();
    deadband_y_ = get_parameter("deadband_y").as_double();
    vel_smooth_factor_ = get_parameter("vel_smooth_factor").as_double();

    declare_parameter("camera.fx", 270.0);
    declare_parameter("camera.fy", 270.0);
    declare_parameter("camera.cx", 320.0);
    declare_parameter("camera.cy", 240.0);

    // Runtime visual servoing & smooth motion parameters
    declare_parameter("stand_off_distance", 15.0);
    declare_parameter("desired_target_size", 0.12);
    declare_parameter("max_acceleration", 2.0);
    declare_parameter("image_deadband", 20.0);
    declare_parameter("yaw_gain", 0.005);
    declare_parameter("altitude_gain", 0.005);
    declare_parameter("smoothing_factor", 0.20);
    declare_parameter("feedforward_gain", 0.50);
    declare_parameter("bbox_size_smooth_alpha", 0.25);
    declare_parameter("recovery_yaw_tau", 0.566667);

    desired_target_size_ = get_parameter("desired_target_size").as_double();
    max_acceleration_ = get_parameter("max_acceleration").as_double();
    image_deadband_ = get_parameter("image_deadband").as_double();
    yaw_gain_ = get_parameter("yaw_gain").as_double();
    altitude_gain_ = get_parameter("altitude_gain").as_double();
    smoothing_factor_ = get_parameter("smoothing_factor").as_double();
    feedforward_gain_ = get_parameter("feedforward_gain").as_double();
    bbox_size_smooth_alpha_ = get_parameter("bbox_size_smooth_alpha").as_double();
    recovery_yaw_tau_ = get_parameter("recovery_yaw_tau").as_double();

    yaw_controller_.setFilterTimeConstant(recovery_yaw_tau_);

    target_pos_alpha_ = get_parameter("target_pos_alpha").as_double();
    target_vel_alpha_ = get_parameter("target_vel_alpha").as_double();
    pos_jitter_deadband_ = get_parameter("pos_jitter_deadband").as_double();
    pixel_jitter_deadband_ = get_parameter("pixel_jitter_deadband").as_double();
    trajectory_wn_ = get_parameter("trajectory_wn").as_double();
    trajectory_zeta_ = get_parameter("trajectory_zeta").as_double();
    min_radius_ = get_parameter("min_radius").as_double();
    max_radius_ = get_parameter("max_radius").as_double();

    follow_mode_ = get_parameter("follow_mode").as_string();
    approach_speed_ = get_parameter("approach_speed").as_double();
    approach_threshold_ = get_parameter("approach_threshold").as_double();
    recovery_timeout_ = get_parameter("recovery_timeout").as_double();
    target_acquisition_grace_period_ = get_parameter("target_acquisition_grace_period").as_double();
    side_offset_angle_deg_ = get_parameter("side_offset_angle_deg").as_double();

    parameter_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&FollowControllerNode::onSetParameters, this, std::placeholders::_1)
    );

    target_state_estimator_.init(
        target_pos_alpha_,
        target_vel_alpha_,
        0.25,
        pos_jitter_deadband_,
        pixel_jitter_deadband_);

    trajectory_generator_.init(trajectory_wn_, trajectory_zeta_, max_velocity_);

    event_manager_ = std::make_unique<EventManager>(this);
    log_manager_ = std::make_unique<LogManager>(this);
    health_manager_ = std::make_unique<HealthManager>(this);

    velocity_controller_.init(kp_, ki_, kd_);
    yaw_controller_.init(kp_, ki_, kd_);

    selected_target_sub_ = create_subscription<messages::msg::SelectedTarget>(
        "/mission/selected_target", 10,
        std::bind(&FollowControllerNode::selectedTargetCallback, this, std::placeholders::_1));

    target_state_sub_ = create_subscription<messages::msg::TargetState>(
        "/targets/target_state", 10,
        std::bind(&FollowControllerNode::targetStateCallback, this, std::placeholders::_1));

    mission_state_sub_ = create_subscription<messages::msg::MissionState>(
        "/mission/state", 10,
        std::bind(&FollowControllerNode::missionStateCallback, this, std::placeholders::_1));

    follow_command_pub_ = create_publisher<messages::msg::VelocityCommand>(
        "/control/follow_command", 10);

    observation_point_pub_ = create_publisher<messages::msg::ObservationPoint>(
        "/control/observation_point", 10);

    target_state_pub_ = create_publisher<messages::msg::TargetState>(
        "/control/target_state", 10);

    follow_target_server_ = rclcpp_action::create_server<FollowTarget>(
        this,
        "follow_target",
        std::bind(&FollowControllerNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&FollowControllerNode::handleCancel, this, std::placeholders::_1),
        std::bind(&FollowControllerNode::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
        "FollowController initialised — standoff=%.1f m, view_angle=%.1f°, "
        "wn=%.1f rad/s, zeta=%.1f (critically damped trajectory generator)",
        desired_standoff_distance_,
        desired_view_angle_deg_,
        trajectory_wn_,
        trajectory_zeta_);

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
}

// ---------------------------------------------------------------------------
// Destructor
// ---------------------------------------------------------------------------

FollowControllerNode::~FollowControllerNode()
{
    follow_active_ = false;
    if (current_active_flag_)
    {
        *current_active_flag_ = false;
    }
    if (follow_thread_.joinable())
    {
        follow_thread_.join();
    }
}

// ---------------------------------------------------------------------------
// Callbacks
// ---------------------------------------------------------------------------

void FollowControllerNode::selectedTargetCallback(
    const messages::msg::SelectedTarget::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (msg->valid)
    {
        current_selected_target_id_ = msg->target_id;
        target_selected_valid_ = true;
    }
    else
    {
        target_selected_valid_ = false;
    }
}

void FollowControllerNode::targetStateCallback(
    const messages::msg::TargetState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(state_mutex_);
    target_states_[msg->target_id] = *msg;
}

void FollowControllerNode::missionStateCallback(
    const messages::msg::MissionState::SharedPtr msg)
{
    (void)msg;
}

// ---------------------------------------------------------------------------
// Action server
// ---------------------------------------------------------------------------

rclcpp_action::GoalResponse FollowControllerNode::handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowTarget::Goal> goal)
{
    (void)uuid;
    (void)goal;
    RCLCPP_INFO(get_logger(), "Follow goal received");
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FollowControllerNode::handleCancel(
    const std::shared_ptr<GoalHandleFollowTarget> goal_handle)
{
    (void)goal_handle;
    RCLCPP_INFO(get_logger(), "Follow goal cancelled");
    return rclcpp_action::CancelResponse::ACCEPT;
}

void FollowControllerNode::handleAccepted(
    const std::shared_ptr<GoalHandleFollowTarget> goal_handle)
{
    execute(goal_handle);
}

void FollowControllerNode::execute(
    const std::shared_ptr<GoalHandleFollowTarget> goal_handle)
{
    if (current_active_flag_)
    {
        *current_active_flag_ = false;
    }
    if (follow_thread_.joinable())
    {
        follow_thread_.detach();
    }

    follow_active_ = true;
    current_active_flag_ = std::make_shared<std::atomic<bool>>(true);
    follow_thread_ = std::thread(&FollowControllerNode::followThreadFunc, this, goal_handle, current_active_flag_);
}

// ---------------------------------------------------------------------------
// Follow thread
// ---------------------------------------------------------------------------

void FollowControllerNode::followThreadFunc(
    const std::shared_ptr<GoalHandleFollowTarget> goal_handle,
    std::shared_ptr<std::atomic<bool>> active_flag)
{
    auto goal = goal_handle->get_goal();
    uint32_t target_id = goal->target_id;

    if (goal->desired_distance > 0.0f)
    {
        set_parameter(rclcpp::Parameter("desired_standoff_distance", static_cast<double>(goal->desired_distance)));
    }

    double desired_standoff = desired_standoff_distance_;
    get_parameter("desired_standoff_distance", desired_standoff);

    double view_angle_deg = desired_view_angle_deg_;
    get_parameter("desired_view_angle_deg", view_angle_deg);

    double side_offset_deg = 0.0;
    get_parameter("side_offset_angle_deg", side_offset_deg);

    const double desired_alt_above_target =
        computeDesiredAltitude(desired_standoff, view_angle_deg);

    log_manager_->logInfo(
        "Target follow started for target: " + std::to_string(target_id) +
        " | standoff=" + std::to_string(desired_standoff) +
        " m | view_angle=" + std::to_string(view_angle_deg) +
        "° | desired_alt_above_target=" + std::to_string(desired_alt_above_target) + " m");

    // Initialize stateful modules ONCE at start
    target_state_estimator_.init(
        target_pos_alpha_,
        target_vel_alpha_,
        0.25,
        pos_jitter_deadband_,
        pixel_jitter_deadband_);

    trajectory_generator_.init(trajectory_wn_, trajectory_zeta_, max_velocity_);

    double min_safety_margin = 5.0; // 5m min horizontal offset from target
    observation_planner_.init(desired_standoff, view_angle_deg, side_offset_deg, min_safety_margin, min_radius_, max_radius_);

    velocity_controller_.init(kp_, ki_, kd_);
    yaw_controller_.init(kp_, ki_, kd_);

    smoothed_vx_ = 0.0;
    smoothed_vy_ = 0.0;
    smoothed_vz_ = 0.0;
    smoothed_yaw_ = 0.0;
    smoothed_bbox_size_ = 0.0;
    last_valid_observation_bearing_ = 0.0;
    has_valid_observation_bearing_ = false;

    transitionTo(GuidanceState::TARGET_SELECTED, "Follow action started");

    double prev_standoff = desired_standoff;
    double prev_view_angle = view_angle_deg;
    double prev_side_offset = side_offset_deg;
    double prev_pos_alpha = target_pos_alpha_;
    double prev_vel_alpha = target_vel_alpha_;
    double prev_pos_jitter = pos_jitter_deadband_;
    double prev_pixel_jitter = pixel_jitter_deadband_;
    double prev_wn = trajectory_wn_;
    double prev_zeta = trajectory_zeta_;

    rclcpp::Rate rate(10.0); // 10 Hz
    auto last_time = now();
    const auto follow_start_time = now();

    bool in_recovery = false;
    bool recovery_expired = false;
    rclcpp::Time recovery_start_time{0, 0, RCL_ROS_TIME};

    while (rclcpp::ok() && *active_flag)
    {
        if (goal_handle->is_canceling())
        {
            auto result = std::make_shared<FollowTarget::Result>();
            result->success = false;
            result->reason = "Goal cancelled";
            goal_handle->canceled(result);
            log_manager_->logInfo("Follow cancelled for target " + std::to_string(target_id));
            *active_flag = false;
            follow_active_ = false;
            transitionTo(GuidanceState::IDLE, "Follow goal cancelled");
            return;
        }

        // Load cached parameters
        std::string current_mode = follow_mode_;
        double approach_threshold = approach_threshold_;
        double recovery_timeout = recovery_timeout_;
        double target_acquisition_grace_period = target_acquisition_grace_period_;

        double kp_yaw_image = kp_yaw_image_;
        double yaw_deadband_outer = yaw_deadband_outer_;
        double yaw_deadband_inner = yaw_deadband_inner_;
        double yaw_smooth_factor = yaw_smooth_factor_;
        double vel_smooth_factor = vel_smooth_factor_;

        double view_angle_deg = desired_view_angle_deg_;
        double desired_standoff = desired_standoff_distance_;
        double side_offset_deg = side_offset_angle_deg_;

        // Dynamic Parameter updates
        if (desired_standoff != prev_standoff || view_angle_deg != prev_view_angle || 
            side_offset_deg != prev_side_offset)
        {
            observation_planner_.setParameters(desired_standoff, view_angle_deg, side_offset_deg, min_safety_margin, min_radius_, max_radius_);
            
            if (side_offset_deg != prev_side_offset && 
                (guidance_state_ == GuidanceState::HOLD_STANDOFF || guidance_state_ == GuidanceState::TRACK_MOVING_TARGET))
            {
                transitionTo(GuidanceState::REPOSITION, "Operator changed viewing side offset");
            }
            
            prev_standoff = desired_standoff;
            prev_view_angle = view_angle_deg;
            prev_side_offset = side_offset_deg;
        }

        if (target_pos_alpha_ != prev_pos_alpha || target_vel_alpha_ != prev_vel_alpha || 
            pos_jitter_deadband_ != prev_pos_jitter || pixel_jitter_deadband_ != prev_pixel_jitter)
        {
            target_state_estimator_.setParameters(target_pos_alpha_, target_vel_alpha_, 0.25, pos_jitter_deadband_, pixel_jitter_deadband_);
            prev_pos_alpha = target_pos_alpha_;
            prev_vel_alpha = target_vel_alpha_;
            prev_pos_jitter = pos_jitter_deadband_;
            prev_pixel_jitter = pixel_jitter_deadband_;
        }

        if (trajectory_wn_ != prev_wn || trajectory_zeta_ != prev_zeta)
        {
            trajectory_generator_.setParameters(trajectory_wn_, trajectory_zeta_, max_velocity_);
            prev_wn = trajectory_wn_;
            prev_zeta = trajectory_zeta_;
        }

        // Support operator target swap
        uint32_t local_selected_id = 0;
        bool local_selected_valid = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            local_selected_id = current_selected_target_id_;
            local_selected_valid = target_selected_valid_;
        }

        if (local_selected_valid && local_selected_id != target_id)
        {
            log_manager_->logInfo("Target switched from " + std::to_string(target_id) + " to " + std::to_string(local_selected_id) + ". Resetting all states.");
            target_id = local_selected_id;
            
            velocity_controller_.reset();
            yaw_controller_.reset();
            target_state_estimator_.reset();
            trajectory_generator_.reset();
            observation_planner_.reset();
            smoothed_bbox_size_ = 0.0;
            
            target_state_estimator_.init(
                target_pos_alpha_,
                target_vel_alpha_,
                0.25,
                pos_jitter_deadband_,
                pixel_jitter_deadband_);
            trajectory_generator_.init(trajectory_wn_, trajectory_zeta_, max_velocity_);
            observation_planner_.init(desired_standoff, view_angle_deg, side_offset_deg, min_safety_margin, min_radius_, max_radius_);
            
            transitionTo(GuidanceState::TARGET_SELECTED, "New target ID selected");
        }

        auto current_time = now();
        double dt = (current_time - last_time).seconds();
        last_time = current_time;

        // Get target state
        messages::msg::TargetState target_state;
        bool has_target_state = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            auto it = target_states_.find(target_id);
            if (it != target_states_.end())
            {
                target_state = it->second;
                has_target_state = true;
            }
        }

        // Check target lost
        bool target_lost = false;
        std::string fail_reason = "";
        const double follow_elapsed = (now() - follow_start_time).seconds();
        const bool within_acquisition_grace = follow_elapsed < target_acquisition_grace_period;

        bool tracker_coasting = (has_target_state && target_state.track_state == 2U);

        if (!has_target_state)
        {
            if (!within_acquisition_grace)
            {
                target_lost = true;
                fail_reason = "No target state available";
            }
        }
        else if (target_state.track_state == 3U) // LOST
        {
            target_lost = true;
            fail_reason = "Target state reports track is LOST";
        }
        else if (tracker_coasting) // COASTING
        {
            if (in_recovery && (now() - recovery_start_time).seconds() > recovery_timeout)
            {
                target_lost = true;
                fail_reason = "Target tracking recovery timed out during COASTING";
            }
        }
        else
        {
            double age = (now() - target_state.header.stamp).seconds();
            if (age > 5.0 && !within_acquisition_grace)
            {
                target_lost = true;
                fail_reason = "Target state update timed out (age = " + std::to_string(age) + "s)";
            }
        }

        // Recovery handling
        if (target_lost || tracker_coasting)
        {
            if (!in_recovery)
            {
                in_recovery = true;
                recovery_expired = false;
                recovery_start_time = now();
                if (tracker_coasting)
                {
                    log_manager_->logWarning("Target " + std::to_string(target_id) +
                        " entered COASTING state. Starting recovery timeout.");
                }
                else
                {
                    log_manager_->logWarning("Target " + std::to_string(target_id) +
                        " lost! Entering predictive recovery mode.");
                }
            }
            else if (!recovery_expired)
            {
                double recovery_elapsed = (now() - recovery_start_time).seconds();
                if (recovery_elapsed > recovery_timeout || (has_target_state && target_state.track_state == 3U))
                {
                    event_manager_->publishEvent(3, target_id,
                        "Target tracking recovery timed out: " + fail_reason);
                    log_manager_->logWarning(
                        "Recovery timeout reached for target " + std::to_string(target_id) +
                        ". Entering hover-hold mode; waiting for reacquisition.");
                    recovery_expired = true;
                }
            }
            else
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "[HoverHold] Waiting for target %u to reappear...", target_id);
            }
        }
        else
        {
            if (in_recovery || recovery_expired)
            {
                in_recovery = false;
                recovery_expired = false;
                log_manager_->logInfo("Target " + std::to_string(target_id) +
                    " reacquired! Resuming normal tracking.");
                velocity_controller_.reset();
                yaw_controller_.reset();
            }
        }

        // -------------------------------------------------------------------
        // STEP 1: Perception Ingestion
        // -------------------------------------------------------------------
        messages::msg::TargetState latest_target;
        bool has_target_details = false;
        (void)has_target_details;
        double projected_pixel_x = 320.0;
        double projected_pixel_y = 240.0;
        bool projection_ok = false;

        if (has_target_state)
        {
            latest_target = target_state;
            has_target_details = true;
            projected_pixel_x = latest_target.bbox_center_x * 640.0;
            projected_pixel_y = latest_target.bbox_center_y * 480.0;

            const geometry_msgs::msg::Point projection_source = latest_target.position;
            
            projection_ok = geometry_manager_.projectWorldPointToImage(
                projection_source,
                projected_pixel_x,
                projected_pixel_y,
                latest_target.header);

            if (!in_recovery || (tracker_coasting && !recovery_expired))
            {
                target_state_estimator_.updateObservation(
                    latest_target.position,
                    latest_target.velocity,
                    projected_pixel_x,
                    projected_pixel_y,
                    now());
            }
            else
            {
                target_state_estimator_.predict(now());
            }
        }
        else if (in_recovery)
        {
            target_state_estimator_.predict(now());
        }

        // Get drone pose
        geometry_msgs::msg::Point drone_position;
        double drone_yaw = 0.0;
        bool drone_pose_ok = geometry_manager_.getDronePose(drone_position, drone_yaw);

        // -------------------------------------------------------------------
        // STEP 2: Target State Estimation
        // -------------------------------------------------------------------
        geometry_msgs::msg::Point target_position = target_state_estimator_.getFilteredPosition();
        geometry_msgs::msg::Vector3 target_velocity = target_state_estimator_.getFilteredVelocity();
        double target_speed_val = std::sqrt(target_velocity.x * target_velocity.x +
                                             target_velocity.y * target_velocity.y +
                                             target_velocity.z * target_velocity.z);

        // -------------------------------------------------------------------
        // STEP 3: Observation Planning & Trajectory Generation
        // -------------------------------------------------------------------
        if (target_state_estimator_.isValid() && drone_pose_ok)
        {
            messages::msg::TargetState current_target_state;
            current_target_state.header.stamp = now();
            current_target_state.header.frame_id = "world";
            current_target_state.target_id = target_id;
            current_target_state.position = target_position;
            current_target_state.velocity = target_velocity;
            current_target_state.confidence = 1.0f;
            current_target_state.track_state = in_recovery ? 2U : 1U;

            if (target_state_pub_) {
                target_state_pub_->publish(current_target_state);
            }

            bool fast_bearing_tracking = (guidance_state_ == GuidanceState::TARGET_SELECTED ||
                                          guidance_state_ == GuidanceState::APPROACH ||
                                          guidance_state_ == GuidanceState::TRACK_MOVING_TARGET ||
                                          guidance_state_ == GuidanceState::TARGET_LOST);

            const double reposition_speed = 1.5;
            messages::msg::ObservationPoint obs_pt = observation_planner_.computeObservationPoint(
                current_target_state, drone_position, drone_yaw, current_mode, reposition_speed, dt, fast_bearing_tracking);

            if (observation_point_pub_) {
                observation_point_pub_->publish(obs_pt);
            }

            trajectory_generator_.updateWithObservationPoint(obs_pt, drone_position, dt);
        }

        const auto& setpoint = trajectory_generator_.getSetpoint();

        // -------------------------------------------------------------------
        // STEP 3.5: Guidance State Machine Transitions
        // -------------------------------------------------------------------
        if (target_lost)
        {
            if (guidance_state_ != GuidanceState::TARGET_LOST)
            {
                transitionTo(GuidanceState::TARGET_LOST, "Target visibility lost");
            }
        }
        else
        {
            if (guidance_state_ == GuidanceState::TARGET_LOST || guidance_state_ == GuidanceState::IDLE)
            {
                transitionTo(GuidanceState::APPROACH, "Target visible / reacquired");
            }

            if (target_state_estimator_.isValid() && drone_pose_ok && setpoint.valid)
            {
                // ---------------------------------------------------------------------------
                // Horizontal-only distance geometry: D_horizontal = H / tan(view_angle)
                //   - desired_D_horizontal is the target ground-plane standoff distance
                //   - d_world_horiz is the actual horizontal distance from drone to target
                //   - Only horizontal distance is used for approach / hold / resume decisions
                //   - Altitude control is NOT affected by these transitions
                // ---------------------------------------------------------------------------
                const double current_alt_above_target_sm =
                    std::max(drone_position.z - target_position.z, 0.5);
                const double view_angle_rad_sm = view_angle_deg * M_PI / 180.0;
                const double desired_D_horizontal =
                    current_alt_above_target_sm / std::tan(view_angle_rad_sm);

                const double d_world_horiz = std::sqrt(
                    (drone_position.x - target_position.x) * (drone_position.x - target_position.x) +
                    (drone_position.y - target_position.y) * (drone_position.y - target_position.y));

                // Signed horizontal error: positive = too far, negative = too close
                const double horiz_err = d_world_horiz - desired_D_horizontal;

                // Tolerance band for stop/resume deadband (use approach_threshold as tolerance)
                const double distance_tolerance = approach_threshold;

                // standoff_error for moving-target tracking: how far off the ideal horizontal standoff
                const double standoff_error = std::abs(horiz_err);

                const double target_speed = std::sqrt(target_velocity.x * target_velocity.x +
                                                     target_velocity.y * target_velocity.y);

                double target_heading = 0.0;
                if (target_speed > 0.3)
                {
                    target_heading = std::atan2(target_velocity.y, target_velocity.x);
                }

                double current_side_offset = side_offset_deg;
                double side_offset_rad = current_side_offset * M_PI / 180.0;
                double desired_bearing = target_heading + side_offset_rad;
                while (desired_bearing >  M_PI) desired_bearing -= 2.0 * M_PI;
                while (desired_bearing < -M_PI) desired_bearing += 2.0 * M_PI;

                double current_bearing = 0.0;
                const double dx = drone_position.x - target_position.x;
                const double dy = drone_position.y - target_position.y;
                if (d_world_horiz > 0.01) {
                    current_bearing = std::atan2(dy, dx);
                }

                double bearing_diff = desired_bearing - current_bearing;
                while (bearing_diff >  M_PI) bearing_diff -= 2.0 * M_PI;
                while (bearing_diff < -M_PI) bearing_diff += 2.0 * M_PI;

                switch (guidance_state_)
                {
                    case GuidanceState::TARGET_SELECTED:
                        transitionTo(GuidanceState::APPROACH, "Entering approach phase");
                        break;

                    case GuidanceState::APPROACH:
                        // Stop approaching once within tolerance of the desired horizontal standoff.
                        // Uses horizontal distance only — altitude changes do NOT trigger this.
                        if (d_world_horiz <= desired_D_horizontal + distance_tolerance)
                        {
                            transitionTo(GuidanceState::HOLD_STANDOFF,
                                "Within horizontal standoff: D_horiz=" +
                                std::to_string(d_world_horiz) +
                                " desired=" + std::to_string(desired_D_horizontal));
                        }
                        break;

                    case GuidanceState::HOLD_STANDOFF:
                        if (target_speed > 0.5)
                        {
                            transitionTo(GuidanceState::TRACK_MOVING_TARGET, "Target motion detected");
                        }
                        else if (std::abs(bearing_diff) > 0.25) // ~14 degrees
                        {
                            transitionTo(GuidanceState::REPOSITION, "Desired viewing side changed");
                        }
                        // Resume approach if drone drifts too far beyond desired standoff.
                        // This is the hysteresis resume band: only re-approach if distance
                        // exceeds desired_D_horizontal + distance_tolerance (not just any drift).
                        else if (d_world_horiz > desired_D_horizontal + distance_tolerance)
                        {
                            transitionTo(GuidanceState::APPROACH,
                                "Drifted beyond standoff resume band: D_horiz=" +
                                std::to_string(d_world_horiz) +
                                " threshold=" + std::to_string(desired_D_horizontal + distance_tolerance));
                        }
                        break;

                    case GuidanceState::TRACK_MOVING_TARGET:
                        // Return to HOLD when target stops AND horizontal standoff error is small
                        if (standoff_error < 1.0 && target_speed < 0.3)
                        {
                            transitionTo(GuidanceState::HOLD_STANDOFF,
                                "Target stopped and horizontal standoff restored");
                        }
                        break;

                    case GuidanceState::REPOSITION:
                        if (std::abs(bearing_diff) < 0.08) // ~4.5 degrees
                        {
                            if (target_speed > 0.5 || standoff_error > 2.5)
                            {
                                transitionTo(GuidanceState::TRACK_MOVING_TARGET,
                                    "Reposition finished; target is moving");
                            }
                            else
                            {
                                transitionTo(GuidanceState::HOLD_STANDOFF,
                                    "Reposition finished; holding standoff");
                            }
                        }
                        break;

                    default:
                        break;
                }
            }
        }

        // -------------------------------------------------------------------
        // STEP 3.6: State-Specific Gains & Parameters
        // -------------------------------------------------------------------
        double current_kp = kp_;
        double current_kd = kd_;
        double current_zeta = trajectory_zeta_;

        if (guidance_state_ == GuidanceState::APPROACH)
        {
            current_kp = kp_ * 1.3;
            current_kd = kd_ * 1.0;
            current_zeta = trajectory_zeta_ * 0.95;
        }
        else if (guidance_state_ == GuidanceState::HOLD_STANDOFF)
        {
            current_kp = kp_ * 0.8;
            current_kd = kd_ * 1.5;
            current_zeta = trajectory_zeta_ * 1.2;
        }
        else if (guidance_state_ == GuidanceState::TRACK_MOVING_TARGET)
        {
            current_kp = kp_ * 1.0;
            current_kd = kd_ * 1.2;
            current_zeta = trajectory_zeta_ * 1.0;
        }
        else if (guidance_state_ == GuidanceState::REPOSITION)
        {
            current_kp = kp_ * 0.8;
            current_kd = kd_ * 1.5;
            current_zeta = trajectory_zeta_ * 1.2;
        }

        velocity_controller_.setGains(current_kp, ki_, current_kd);
        trajectory_generator_.setParameters(trajectory_wn_, current_zeta, max_velocity_);

        // -------------------------------------------------------------------
        // STEP 4: Guidance & Control Execution
        // -------------------------------------------------------------------
        if (drone_pose_ok && target_state_estimator_.isValid() && setpoint.valid)
        {
            const double err_world_x = setpoint.position.x - drone_position.x;
            const double err_world_y = setpoint.position.y - drone_position.y;
            const double err_world_z = setpoint.position.z - drone_position.z;

            // Rotate world-frame error into body frame using current yaw
            const double cos_yaw = std::cos(drone_yaw);
            const double sin_yaw = std::sin(drone_yaw);
            const double geom_error_x =  err_world_x * cos_yaw + err_world_y * sin_yaw;
            const double geom_error_y = -err_world_x * sin_yaw + err_world_y * cos_yaw;
            const double geom_error_z =  err_world_z;

            // Geometry metrics for feedback and logging
            // D_horizontal = horizontal ground-plane distance only (no altitude component)
            const double current_alt_above_target = std::max(drone_position.z - target_position.z, 0.5);
            const double d_world_horiz = std::sqrt(
                (drone_position.x - target_position.x) * (drone_position.x - target_position.x) +
                (drone_position.y - target_position.y) * (drone_position.y - target_position.y));
            const double actual_view_angle_deg =
                std::atan2(current_alt_above_target, std::max(d_world_horiz, 0.01)) * 180.0 / M_PI;
            // desired_D_horizontal = H / tan(view_angle) — 30° geometry
            const double desired_D_horizontal_ctrl =
                current_alt_above_target / std::tan(view_angle_deg * M_PI / 180.0);
            // tracking_err: how far drone is from the ideal horizontal standoff (horizontal only)
            const double tracking_err = std::abs(d_world_horiz - desired_D_horizontal_ctrl);

            // Velocity PD controller (body frame errors)
            double cmd_vx = 0.0;
            double cmd_vy = 0.0;
            double cmd_vz = 0.0;
            velocity_controller_.compute(geom_error_x, geom_error_y, geom_error_z, dt,
                                         cmd_vx, cmd_vy, cmd_vz);

            // Target velocity feedforward (ISSUE 8):
            // Bounded, horizontal body frame only, disabled during recovery or coasting.
            // Ground targets have 0 vertical velocity feedforward to maintain steady altitude.
            double kFeedforwardGain = (in_recovery || tracker_coasting) ? 0.0 : feedforward_gain_;
            double bounded_target_vel_x = std::clamp(target_velocity.x, -5.0, 5.0);
            double bounded_target_vel_y = std::clamp(target_velocity.y, -5.0, 5.0);
            const double target_vel_body_x = kFeedforwardGain *
                ( bounded_target_vel_x * cos_yaw + bounded_target_vel_y * sin_yaw);
            const double target_vel_body_y = kFeedforwardGain *
                (-bounded_target_vel_x * sin_yaw + bounded_target_vel_y * cos_yaw);
            cmd_vx += target_vel_body_x;
            cmd_vy += target_vel_body_y;
            // Standoff stopping behavior: zero out horizontal velocity when holding standoff at stationary target
            if (guidance_state_ == GuidanceState::HOLD_STANDOFF && target_speed_val < 0.3)
            {
                cmd_vx = 0.0;
                cmd_vy = 0.0;
            }

            // NOTE (ISSUE 1 & 2 & 6): Visual Servoing translations (cmd_vx_vis, cmd_vy_vis, cmd_vz_vis)
            // are NOT added. Geometric 3D PD control is the single source of truth for translation.
            // Yaw is controlled exclusively by yaw_controller_.

            // Yaw control
            double cmd_yaw_rate = 0.0;
            const double pixel_error_x = (projection_ok ? projected_pixel_x : (latest_target.bbox_center_x * 640.0)) - 320.0;

            if (in_recovery || !projection_ok)
            {
                // Recovery or TF missing: point toward target in world frame
                double heading_to_target = std::atan2(
                    target_position.y - drone_position.y,
                    target_position.x - drone_position.x);
                double yaw_error = heading_to_target - drone_yaw;
                while (yaw_error >  M_PI) yaw_error -= 2.0 * M_PI;
                while (yaw_error < -M_PI) yaw_error += 2.0 * M_PI;
                cmd_yaw_rate = yaw_controller_.compute(yaw_error, dt);
            }
            else
            {
                // Normal tracking: steer using image pixel error only
                cmd_yaw_rate = yaw_controller_.computeImageCentering(
                    pixel_error_x,
                    kp_yaw_image,
                    yaw_deadband_outer,
                    yaw_deadband_inner,
                    yaw_smooth_factor,
                    max_yaw_rate_,
                    dt);
            }

            // Visibility Scaling Factor: slow down translation if target is near image boundary
            double visibility_factor = 1.0;
            double current_pixel_x = projection_ok ? projected_pixel_x : (latest_target.bbox_center_x * 640.0);
            double pixel_error_x_for_visibility = current_pixel_x - 320.0;
            const double max_pixel_offset = 320.0;
            if (std::abs(pixel_error_x_for_visibility) > 100.0)
            {
                visibility_factor = std::max(0.1, 1.0 - (std::abs(pixel_error_x_for_visibility) - 100.0) / (max_pixel_offset - 100.0));
            }

            double current_pixel_y = projection_ok ? projected_pixel_y : (latest_target.bbox_center_y * 480.0);
            double pixel_error_y_for_visibility = current_pixel_y - 240.0;
            const double max_pixel_offset_y = 240.0;
            double visibility_factor_y = 1.0;
            if (std::abs(pixel_error_y_for_visibility) > 80.0)
            {
                visibility_factor_y = std::max(0.1, 1.0 - (std::abs(pixel_error_y_for_visibility) - 80.0) / (max_pixel_offset_y - 80.0));
            }
            double overall_visibility_factor = std::min(visibility_factor, visibility_factor_y);

            // Scale translation velocity if target is near image boundary
            cmd_vx *= overall_visibility_factor;
            cmd_vy *= overall_visibility_factor;
            cmd_vz *= overall_visibility_factor;

            // Acceleration limiting (ISSUE 2 & 5)
            if (dt > 0.0 && max_acceleration_ > 0.0)
            {
                double max_dv = max_acceleration_ * dt;
                double dv_x = cmd_vx - smoothed_vx_;
                double dv_y = cmd_vy - smoothed_vy_;
                double dv_z = cmd_vz - smoothed_vz_;
                double dv_mag = std::sqrt(dv_x * dv_x + dv_y * dv_y + dv_z * dv_z);
                if (dv_mag > max_dv && dv_mag > 1e-6)
                {
                    cmd_vx = smoothed_vx_ + dv_x * (max_dv / dv_mag);
                    cmd_vy = smoothed_vy_ + dv_y * (max_dv / dv_mag);
                    cmd_vz = smoothed_vz_ + dv_z * (max_dv / dv_mag);
                }
            }

            // Output smoothing
            if (dt > 0.0 && dt < 1.0)
            {
                double alpha_vel = vel_smooth_factor;
                if (vel_smooth_factor > 0.0 && vel_smooth_factor < 1.0) {
                    double tau_vel = 0.1 * (1.0 - vel_smooth_factor) / vel_smooth_factor;
                    alpha_vel = dt / (tau_vel + dt);
                }
                double alpha_yaw = yaw_smooth_factor;
                if (yaw_smooth_factor > 0.0 && yaw_smooth_factor < 1.0) {
                    double tau_yaw = 0.1 * (1.0 - yaw_smooth_factor) / yaw_smooth_factor;
                    alpha_yaw = dt / (tau_yaw + dt);
                }

                smoothed_vx_  = (1.0 - alpha_vel) * smoothed_vx_  + alpha_vel * cmd_vx;
                smoothed_vy_  = (1.0 - alpha_vel) * smoothed_vy_  + alpha_vel * cmd_vy;
                smoothed_vz_  = (1.0 - alpha_vel) * smoothed_vz_  + alpha_vel * cmd_vz;
                smoothed_yaw_ = (1.0 - alpha_yaw) * smoothed_yaw_ + alpha_yaw * cmd_yaw_rate;
            }
            else
            {
                smoothed_vx_  = cmd_vx;
                smoothed_vy_  = cmd_vy;
                smoothed_vz_  = cmd_vz;
                smoothed_yaw_ = cmd_yaw_rate;
            }

            if (recovery_expired)
            {
                smoothed_vx_  = 0.0;
                smoothed_vy_  = 0.0;
                smoothed_vz_  = 0.0;
                smoothed_yaw_ = 0.0;
            }

            // Speed clamp (ISSUE 5)
            double smoothed_speed = std::sqrt(smoothed_vx_ * smoothed_vx_ +
                                              smoothed_vy_ * smoothed_vy_ +
                                              smoothed_vz_ * smoothed_vz_);
            if (smoothed_speed > max_velocity_ && smoothed_speed > 1e-6)
            {
                const double scale = max_velocity_ / smoothed_speed;
                smoothed_vx_ *= scale;
                smoothed_vy_ *= scale;
                smoothed_vz_ *= scale;
                velocity_controller_.setSaturation(true, true, true);
            }
            else
            {
                velocity_controller_.setSaturation(false, false, false);
            }

            smoothed_yaw_ = std::clamp(smoothed_yaw_, -max_yaw_rate_, max_yaw_rate_);

            // Diagnostic logging — explicitly shows horizontal distance geometry
            RCLCPP_INFO(get_logger(),
                "[FOLLOW] [%s] Target:[%.2f,%.2f,%.2f] UAV:[%.2f,%.2f,%.2f] "
                "D_horiz:%.2f DesiredD_horiz:%.2f TrackErr:%.2f Alt:%.2f ViewAngle:%.1f° "
                "ErrBody:[%.3f,%.3f,%.3f] Vel:[%.3f,%.3f,%.3f] Yaw:%.3f",
                stateToString(guidance_state_).c_str(),
                target_position.x, target_position.y, target_position.z,
                drone_position.x, drone_position.y, drone_position.z,
                d_world_horiz, desired_D_horizontal_ctrl, tracking_err,
                current_alt_above_target, actual_view_angle_deg,
                geom_error_x, geom_error_y, geom_error_z,
                smoothed_vx_, smoothed_vy_, smoothed_vz_, smoothed_yaw_);

            // Publish VelocityCommand
            messages::msg::VelocityCommand vel_cmd;
            vel_cmd.header.stamp      = now();
            vel_cmd.header.frame_id   = "base_link";
            vel_cmd.interface_version = 1;
            vel_cmd.linear_x          = smoothed_vx_;
            vel_cmd.linear_y          = smoothed_vy_;
            vel_cmd.linear_z          = smoothed_vz_;
            vel_cmd.angular_roll      = 0.0;
            vel_cmd.angular_pitch     = 0.0;
            vel_cmd.angular_yaw       = smoothed_yaw_;
            follow_command_pub_->publish(vel_cmd);

            // Feedback
            auto feedback = std::make_shared<FollowTarget::Feedback>();
            feedback->current_distance = d_world_horiz;
            feedback->target_speed     = target_speed_val;
            feedback->tracking_error   = tracking_err;
            goal_handle->publish_feedback(feedback);
        }
        else
        {
            messages::msg::VelocityCommand vel_cmd;
            vel_cmd.header.stamp = now();
            vel_cmd.header.frame_id = "base_link";
            vel_cmd.interface_version = 1;
            follow_command_pub_->publish(vel_cmd);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "TF, drone pose or target estimator initializing...");
        }

        rate.sleep();
    }
}

rcl_interfaces::msg::SetParametersResult FollowControllerNode::onSetParameters(const std::vector<rclcpp::Parameter>& parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";

    for (const auto& param : parameters)
    {
        std::string name = param.get_name();
        if (name == "follow_mode") {
            follow_mode_ = param.as_string();
        } else if (name == "approach_speed") {
            approach_speed_ = param.as_double();
        } else if (name == "approach_threshold") {
            approach_threshold_ = param.as_double();
        } else if (name == "recovery_timeout") {
            recovery_timeout_ = param.as_double();
        } else if (name == "target_acquisition_grace_period") {
            target_acquisition_grace_period_ = param.as_double();
        } else if (name == "kp_yaw_image") {
            kp_yaw_image_ = param.as_double();
        } else if (name == "yaw_deadband_outer") {
            yaw_deadband_outer_ = param.as_double();
        } else if (name == "yaw_deadband_inner") {
            yaw_deadband_inner_ = param.as_double();
        } else if (name == "yaw_smooth_factor") {
            yaw_smooth_factor_ = param.as_double();
        } else if (name == "kp_vy_image") {
            kp_vy_image_ = param.as_double();
        } else if (name == "kp_vz_image") {
            kp_vz_image_ = param.as_double();
        } else if (name == "deadband_x") {
            deadband_x_ = param.as_double();
        } else if (name == "deadband_y") {
            deadband_y_ = param.as_double();
        } else if (name == "vel_smooth_factor") {
            vel_smooth_factor_ = param.as_double();
        } else if (name == "max_yaw_rate") {
            max_yaw_rate_ = param.as_double();
        } else if (name == "desired_standoff_distance") {
            desired_standoff_distance_ = param.as_double();
        } else if (name == "desired_view_angle_deg") {
            desired_view_angle_deg_ = param.as_double();
        } else if (name == "side_offset_angle_deg") {
            side_offset_angle_deg_ = param.as_double();
        } else if (name == "target_pos_alpha") {
            target_pos_alpha_ = param.as_double();
        } else if (name == "target_vel_alpha") {
            target_vel_alpha_ = param.as_double();
        } else if (name == "pos_jitter_deadband") {
            pos_jitter_deadband_ = param.as_double();
        } else if (name == "pixel_jitter_deadband") {
            pixel_jitter_deadband_ = param.as_double();
        } else if (name == "trajectory_wn") {
            trajectory_wn_ = param.as_double();
        } else if (name == "trajectory_zeta") {
            trajectory_zeta_ = param.as_double();
        } else if (name == "stand_off_distance") {
            desired_standoff_distance_ = param.as_double();
        } else if (name == "desired_target_size") {
            desired_target_size_ = param.as_double();
        } else if (name == "max_acceleration") {
            max_acceleration_ = param.as_double();
        } else if (name == "max_velocity") {
            max_velocity_ = param.as_double();
        } else if (name == "image_deadband") {
            image_deadband_ = param.as_double();
            deadband_x_ = image_deadband_;
            deadband_y_ = image_deadband_;
            yaw_deadband_outer_ = image_deadband_;
            yaw_deadband_inner_ = image_deadband_ * 0.5;
        } else if (name == "yaw_gain") {
            kp_yaw_image_ = param.as_double();
        } else if (name == "altitude_gain") {
            altitude_gain_ = param.as_double();
            kp_vz_image_ = param.as_double();
        } else if (name == "smoothing_factor") {
            smoothing_factor_ = param.as_double();
            vel_smooth_factor_ = param.as_double();
            yaw_smooth_factor_ = param.as_double();
        } else if (name == "feedforward_gain") {
            feedforward_gain_ = param.as_double();
        } else if (name == "bbox_size_smooth_alpha") {
            bbox_size_smooth_alpha_ = param.as_double();
        } else if (name == "recovery_yaw_tau") {
            recovery_yaw_tau_ = param.as_double();
            yaw_controller_.setFilterTimeConstant(recovery_yaw_tau_);
        }
    }
    return result;
}

} // namespace follow_controller

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<follow_controller::FollowControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
