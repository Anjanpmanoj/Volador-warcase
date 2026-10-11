#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <thread>
#include <condition_variable>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "messages/msg/detection_array.hpp"
#include "messages/msg/health_status.hpp"
#include "messages/msg/heartbeat.hpp"
#include "messages/msg/system_log.hpp"
#include "messages/msg/system_event.hpp"

#include "detector/types.hpp"
#include "detector/preprocessor.hpp"
#include "detector/onnx_engine.hpp"
#include "detector/postprocessor.hpp"

namespace detector
{

/**
 * @brief ROS2 Node coordinating the UAV autonomous target detection pipeline.
 *        Subscribes to the configured image topic, runs pre-processing, ONNX inference,
 *        post-processing, and publishes target detections and diagnostics.
 */
class DetectorNode : public rclcpp::Node
{
public:
    /**
     * @brief Constructor
     */
    DetectorNode();

    /**
     * @brief Destructor
     */
    ~DetectorNode();

private:
    /**
     * @brief Callback function triggered upon receiving a new camera image.
     * @param msg Shared pointer to the incoming sensor_msgs/msg/Image
     */
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);

    /**
     * @brief Dynamic parameter configuration callback.
     * @param parameters List of modified parameters
     * @return SetParametersResult indicating success or failure of parameter update
     */
    rcl_interfaces::msg::SetParametersResult onSetParameters(const std::vector<rclcpp::Parameter>& parameters);

    /**
     * @brief Publish a heartbeat message on /heartbeat/detector.
     */
    void publishHeartbeat();

    /**
     * @brief Publish health diagnostics on /health/detector.
     */
    void publishHealth();

    /**
     * @brief Publish a system event lifecycle message on /system/events.
     * @param event_type Event identifier code
     * @param target_id Associated target ID (0 if none)
     * @param description Event message text
     */
    void publishSystemEvent(uint32_t event_type, uint32_t target_id, const std::string& description);

    /**
     * @brief Publish a log entry message to the unified /system/logs topic.
     * @param severity Severity level (1=Info, 2=Warn, 3=Error)
     * @param message Log message text
     */
    void publishSystemLog(uint8_t severity, const std::string& message);

    // Dynamic Parameter callback handle
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;

    // Subscribers
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

    // Publishers
    rclcpp::Publisher<messages::msg::DetectionArray>::SharedPtr detections_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_image_pub_; // Compatibility topic
    rclcpp::Publisher<messages::msg::HealthStatus>::SharedPtr health_pub_;
    rclcpp::Publisher<messages::msg::Heartbeat>::SharedPtr heartbeat_pub_;
    rclcpp::Publisher<messages::msg::SystemLog>::SharedPtr system_log_pub_;
    rclcpp::Publisher<messages::msg::SystemEvent>::SharedPtr system_event_pub_;

    // Timers
    rclcpp::TimerBase::SharedPtr diagnostic_timer_;

    // Core Pipeline Modules (Using Smart Pointers for RAII)
    std::unique_ptr<Preprocessor> preprocessor_;
    std::unique_ptr<ONNXEngine> onnx_engine_;
    std::unique_ptr<Postprocessor> postprocessor_;

    // Pipeline Mutex for thread-safe state sharing
    std::mutex pipeline_mutex_;

    // Configuration / Parameters
    std::string model_path_;
    double confidence_threshold_;
    double iou_threshold_;
    bool use_gpu_;
    bool publish_debug_;
    int input_width_;
    int input_height_;
    std::string image_topic_;
    
    // QoS Configs
    std::string qos_reliability_;
    std::string qos_durability_;
    int qos_depth_;

    // Metrics & Diagnostics Status
    rclcpp::Time last_frame_time_;
    bool camera_active_{false};
    uint32_t error_count_{0};
    uint64_t heartbeat_seq_{0};
    bool target_detected_{false};

    // Smoothed performance diagnostics
    double avg_inference_ms_{0.0};
    double avg_latency_ms_{0.0};
    double current_fps_{0.0};
    rclcpp::Time last_fps_time_;
    int frame_counter_{0};
    uint64_t processed_frames_count_{0};

    // Asynchronous ONNX inference worker
    std::thread worker_thread_;
    std::condition_variable worker_cv_;
    std::mutex worker_mutex_;
    std::atomic<bool> worker_active_{false};
    sensor_msgs::msg::Image::ConstSharedPtr latest_image_msg_;

    void workerThreadFunc();
};

} // namespace detector
