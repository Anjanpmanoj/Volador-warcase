#include "px4_interface/px4_interface_node.hpp"
#include <cmath>
#include <stdexcept>

namespace px4_interface
{

PX4InterfaceNode::PX4InterfaceNode()
: Node("px4_interface_node"),
  telemetry_publisher_(this)
{
    // ----------------------------------------------------------------
    // Declare & load parameters
    // ----------------------------------------------------------------
    validateAndDeclareParameters();

    publish_rate_      = get_parameter("publish_rate").as_double();
    command_rate_      = get_parameter("command_rate").as_double();
    max_velocity_      = get_parameter("max_velocity").as_double();
    max_yaw_rate_      = get_parameter("max_yaw_rate").as_double();
    minimum_altitude_  = get_parameter("minimum_altitude").as_double();
    maximum_altitude_  = get_parameter("maximum_altitude").as_double();
    command_timeout_   = get_parameter("command_timeout").as_double();
    heartbeat_timeout_ = get_parameter("heartbeat_timeout").as_double();
    use_mock_          = get_parameter("use_mock").as_bool();

    // ----------------------------------------------------------------
    // Configure subsystems
    // ----------------------------------------------------------------
    command_validator_.configure(max_velocity_, max_yaw_rate_,
                                  minimum_altitude_, maximum_altitude_,
                                  command_timeout_);

    connection_monitor_.configure(heartbeat_timeout_);

    // ----------------------------------------------------------------
    // Construct diagnostics subsystems
    // ----------------------------------------------------------------
    event_manager_  = std::make_unique<EventManager>(this);
    log_manager_    = std::make_unique<LogManager>(this);
    health_manager_ = std::make_unique<HealthManager>(this);

    // ----------------------------------------------------------------
    // Subscribe to abstract vehicle command from Navigation Controller
    // ----------------------------------------------------------------
    vehicle_command_sub_ = create_subscription<messages::msg::VelocityCommand>(
        "/vehicle/command", 10,
        std::bind(&PX4InterfaceNode::vehicleCommandCallback, this, std::placeholders::_1));

    // ----------------------------------------------------------------
    // Mode-specific setup
    // ----------------------------------------------------------------
    if (use_mock_)
    {
        log_manager_->logInfo("PX4 Interface starting in MOCK mode (internal simulation)");

        // Prime mock state
        mode_manager_.setArmed(true);
        mode_manager_.setMode("OFFBOARD");

        // Simulate a heartbeat so the connection is considered live
        connection_monitor_.updateHeartbeat(now());

        event_manager_->publishEvent(200, 0, "PX4 Interface mock mode initialized");
    }
    else
    {
        log_manager_->logInfo("PX4 Interface starting in BRIDGE mode (connecting to MAVROS)");

        // MAVROS telemetry subscriptions
        mavros_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose", rclcpp::SensorDataQoS(),
            std::bind(&PX4InterfaceNode::mavrosPoseCallback, this, std::placeholders::_1));

        mavros_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            "/mavros/local_position/velocity_local", rclcpp::SensorDataQoS(),
            std::bind(&PX4InterfaceNode::mavrosVelCallback, this, std::placeholders::_1));

        mavros_battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
            "/mavros/battery", rclcpp::SensorDataQoS(),
            std::bind(&PX4InterfaceNode::mavrosBatteryCallback, this, std::placeholders::_1));

        // Publisher for MAVROS setpoint velocity
        mavros_cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
            "/mavros/setpoint_velocity/cmd_vel_unstamped", 10);

        // Command publication timer (MAVROS requires continuous setpoint stream)
        const double cmd_interval_ms = 1000.0 / command_rate_;
        command_timer_ = create_wall_timer(
            std::chrono::duration<double, std::milli>(cmd_interval_ms),
            std::bind(&PX4InterfaceNode::commandLoop, this));

        // Connection health check timer
        connection_check_timer_ = create_wall_timer(
            std::chrono::milliseconds(500),
            std::bind(&PX4InterfaceNode::connectionCheckLoop, this));
    }

    // ----------------------------------------------------------------
    // Telemetry publication timer (both modes)
    // ----------------------------------------------------------------
    const double tel_interval_ms = 1000.0 / publish_rate_;
    telemetry_timer_ = create_wall_timer(
        std::chrono::duration<double, std::milli>(tel_interval_ms),
        std::bind(&PX4InterfaceNode::telemetryLoop, this));

    // ----------------------------------------------------------------
    // Health & heartbeat publication timer
    // ----------------------------------------------------------------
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

    last_telemetry_loop_time_ = now();

    log_manager_->logInfo("PX4 Interface node initialized successfully");
}

PX4InterfaceNode::~PX4InterfaceNode()
{
    log_manager_->logInfo("PX4 Interface node shutting down");
}

// --------------------------------------------------------------------
// Parameter declaration with validation
// --------------------------------------------------------------------
void PX4InterfaceNode::validateAndDeclareParameters()
{
    declare_parameter("publish_rate",     20.0);
    declare_parameter("command_rate",     20.0);
    declare_parameter("max_velocity",      5.0);
    declare_parameter("max_yaw_rate",      1.0);
    declare_parameter("minimum_altitude",  2.0);
    declare_parameter("maximum_altitude", 25.0);
    declare_parameter("command_timeout",   0.5);
    declare_parameter("heartbeat_timeout", 1.5);
    declare_parameter("use_mock",         true);

    // Validate after loading
    auto check_positive = [this](const std::string& name)
    {
        double val = get_parameter(name).as_double();
        if (val <= 0.0)
        {
            RCLCPP_FATAL(get_logger(),
                "Parameter '%s' must be positive (got %f). Aborting.",
                name.c_str(), val);
            throw std::invalid_argument("Parameter " + name + " must be > 0");
        }
    };

    check_positive("publish_rate");
    check_positive("command_rate");
    check_positive("max_velocity");
    check_positive("max_yaw_rate");
    check_positive("minimum_altitude");
    check_positive("maximum_altitude");
    check_positive("command_timeout");
    check_positive("heartbeat_timeout");

    double min_alt = get_parameter("minimum_altitude").as_double();
    double max_alt = get_parameter("maximum_altitude").as_double();
    if (min_alt >= max_alt)
    {
        RCLCPP_FATAL(get_logger(),
            "minimum_altitude (%.1f) must be less than maximum_altitude (%.1f). Aborting.",
            min_alt, max_alt);
        throw std::invalid_argument("minimum_altitude must be < maximum_altitude");
    }
}

// --------------------------------------------------------------------
// Vehicle command callback
// --------------------------------------------------------------------
void PX4InterfaceNode::vehicleCommandCallback(const messages::msg::VelocityCommand::SharedPtr msg)
{
    std::string rejection_reason;
    if (!command_validator_.validate(*msg, now(), rejection_reason))
    {
        RCLCPP_WARN(get_logger(), "Command rejected: %s", rejection_reason.c_str());
        log_manager_->logWarning("Rejected command: " + rejection_reason);
        event_manager_->publishEvent(201, 0, "Command rejected: " + rejection_reason);
        return;
    }

    // Clamp to safety limits (modifies copy)
    messages::msg::VelocityCommand clamped = *msg;

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        double current_alt = telemetry_publisher_.getState().altitude;
        command_validator_.clamp(clamped, current_alt);
        active_cmd_ = clamped;
        command_received_ = true;
    }
}

// --------------------------------------------------------------------
// MAVROS callbacks (bridge mode only)
// --------------------------------------------------------------------
void PX4InterfaceNode::mavrosPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        telemetry_publisher_.updatePosition(msg->pose.position, msg->pose.orientation);
    }
    connection_monitor_.updateHeartbeat(now());
}

void PX4InterfaceNode::mavrosVelCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        telemetry_publisher_.updateVelocity(msg->twist.linear);
    }
    connection_monitor_.updateHeartbeat(now());
}

void PX4InterfaceNode::mavrosBatteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        telemetry_publisher_.updateBattery(static_cast<double>(msg->percentage));
    }
    connection_monitor_.updateHeartbeat(now());
}

// --------------------------------------------------------------------
// Telemetry loop — runs in both modes
// --------------------------------------------------------------------
void PX4InterfaceNode::telemetryLoop()
{
    auto current_time = now();
    double dt = 0.0;

    if (!first_telemetry_loop_)
    {
        dt = (current_time - last_telemetry_loop_time_).seconds();
    }
    else
    {
        first_telemetry_loop_ = false;
    }
    last_telemetry_loop_time_ = current_time;

    std::lock_guard<std::mutex> lock(data_mutex_);

    if (use_mock_)
    {
        // Advance simulated kinematics
        double vx = 0.0, vy = 0.0, vz = 0.0, yaw = 0.0;
        if (command_received_)
        {
            vx  = active_cmd_.linear_x;
            vy  = active_cmd_.linear_y;
            vz  = active_cmd_.linear_z;
            yaw = active_cmd_.angular_yaw;
        }
        telemetry_publisher_.updateMock(vx, vy, vz, yaw, dt);
        connection_monitor_.updateHeartbeat(current_time);   // Always "connected" in mock
    }

    telemetry_publisher_.publish();
}

// --------------------------------------------------------------------
// Command loop — bridge mode only, streams setpoints to MAVROS
// --------------------------------------------------------------------
void PX4InterfaceNode::commandLoop()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!connection_monitor_.isConnected())
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Not connected to MAVROS — suppressing setpoint publication");
        return;
    }

    // Always publish (hovering = zero twist) to keep MAVROS setpoint mode active
    geometry_msgs::msg::Twist twist;
    if (command_received_)
    {
        // Rotate body-frame command velocities to world/local ENU frame using the current heading
        double heading = telemetry_publisher_.getState().heading;
        messages::msg::VelocityCommand world_cmd = active_cmd_;
        world_cmd.linear_x = active_cmd_.linear_x * std::cos(heading) - active_cmd_.linear_y * std::sin(heading);
        world_cmd.linear_y = active_cmd_.linear_x * std::sin(heading) + active_cmd_.linear_y * std::cos(heading);

        twist = command_translator_.translate(world_cmd);

        // Log the active command category at a throttled rate
        std::string cmd_type = command_translator_.identifyCommandType(active_cmd_);
        RCLCPP_DEBUG(get_logger(), "Publishing setpoint: %s", cmd_type.c_str());
    }

    if (mavros_cmd_pub_)
    {
        mavros_cmd_pub_->publish(twist);
        double actual_heading = telemetry_publisher_.getState().heading;
        RCLCPP_INFO(get_logger(),
            "[STAGE3] OutgoingSetpoint: vx_world=%.4f, vy_world=%.4f, vz=%.4f, yaw_rate=%.4f | ActualHeading: %.4f | ActiveCmdBody: [%.4f, %.4f, %.4f, %.4f]",
            twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.z,
            actual_heading,
            active_cmd_.linear_x, active_cmd_.linear_y, active_cmd_.linear_z, active_cmd_.angular_yaw);
    }
}

// --------------------------------------------------------------------
// Connection check loop — bridge mode only
// --------------------------------------------------------------------
void PX4InterfaceNode::connectionCheckLoop()
{
    auto current_time = now();

    connection_monitor_.checkConnection(
        current_time,
        [this]()
        {
            log_manager_->logInfo("Connection to MAVROS/PX4 established");
            event_manager_->publishEvent(202, 0, "MAVROS connection established");
            mode_manager_.setArmed(true);
            mode_manager_.setMode("OFFBOARD");
            telemetry_publisher_.updateMode("OFFBOARD");
        },
        [this]()
        {
            log_manager_->logWarning("Connection to MAVROS/PX4 lost");
            event_manager_->publishEvent(203, 0, "MAVROS connection lost");
            mode_manager_.setArmed(false);
            telemetry_publisher_.updateMode("DISCONNECTED");
        });
}

} // namespace px4_interface

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    try
    {
        auto node = std::make_shared<px4_interface::PX4InterfaceNode>();
        rclcpp::spin(node);
    }
    catch (const std::exception& e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("px4_interface_node"),
            "Fatal startup error: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
