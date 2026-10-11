#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/battery_state.hpp"

#include "messages/msg/velocity_command.hpp"
#include "px4_interface/msg/telemetry_state.hpp"

// Internal modules
#include "px4_interface/command_validator.hpp"
#include "px4_interface/command_translator.hpp"
#include "px4_interface/connection_monitor.hpp"
#include "px4_interface/telemetry_publisher.hpp"
#include "px4_interface/mode_manager.hpp"
#include "px4_interface/event_manager.hpp"
#include "px4_interface/log_manager.hpp"
#include "px4_interface/health_manager.hpp"

namespace px4_interface
{

class PX4InterfaceNode : public rclcpp::Node
{
public:
    PX4InterfaceNode();
    ~PX4InterfaceNode();

private:
    // ----------------------------------------------------------------
    // Modular subsystems
    // ----------------------------------------------------------------
    CommandValidator   command_validator_;
    CommandTranslator  command_translator_;
    ConnectionMonitor  connection_monitor_;
    TelemetryPublisher telemetry_publisher_;
    ModeManager        mode_manager_;

    std::unique_ptr<EventManager>  event_manager_;
    std::unique_ptr<LogManager>    log_manager_;
    std::unique_ptr<HealthManager> health_manager_;

    // ----------------------------------------------------------------
    // Parameters
    // ----------------------------------------------------------------
    double publish_rate_;
    double command_rate_;
    double max_velocity_;
    double max_yaw_rate_;
    double minimum_altitude_;
    double maximum_altitude_;
    double command_timeout_;
    double heartbeat_timeout_;
    bool   use_mock_;

    // ----------------------------------------------------------------
    // Subscriptions
    // ----------------------------------------------------------------
    rclcpp::Subscription<messages::msg::VelocityCommand>::SharedPtr vehicle_command_sub_;

    // MAVROS subscriptions (active when use_mock = false)
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr  mavros_pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr mavros_vel_sub_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr   mavros_battery_sub_;

    // ----------------------------------------------------------------
    // Publishers
    // ----------------------------------------------------------------
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr mavros_cmd_pub_;

    // ----------------------------------------------------------------
    // Timers
    // ----------------------------------------------------------------
    rclcpp::TimerBase::SharedPtr telemetry_timer_;
    rclcpp::TimerBase::SharedPtr command_timer_;
    rclcpp::TimerBase::SharedPtr health_timer_;
    rclcpp::TimerBase::SharedPtr connection_check_timer_;

    // ----------------------------------------------------------------
    // State
    // ----------------------------------------------------------------
    std::mutex data_mutex_;

    // Last validated, clamped command ready to be sent to MAVROS
    messages::msg::VelocityCommand active_cmd_;
    bool command_received_{false};

    rclcpp::Time last_telemetry_loop_time_;
    bool first_telemetry_loop_{true};

    // ----------------------------------------------------------------
    // Callbacks
    // ----------------------------------------------------------------
    void vehicleCommandCallback(const messages::msg::VelocityCommand::SharedPtr msg);

    void mavrosPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void mavrosVelCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void mavrosBatteryCallback(const sensor_msgs::msg::BatteryState::SharedPtr msg);

    // ----------------------------------------------------------------
    // Loops
    // ----------------------------------------------------------------
    void telemetryLoop();
    void commandLoop();
    void connectionCheckLoop();

    // ----------------------------------------------------------------
    // Helpers
    // ----------------------------------------------------------------
    void validateAndDeclareParameters();
};

} // namespace px4_interface
