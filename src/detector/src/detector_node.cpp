#include "detector/detector_node.hpp"
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/image_encodings.hpp"

namespace detector
{

DetectorNode::DetectorNode()
: Node("detector_node"),
  confidence_threshold_(0.25),
  iou_threshold_(0.45),
  use_gpu_(false),
  publish_debug_(true),
  input_width_(640),
  input_height_(640),
  image_topic_("/camera"),
  qos_reliability_("best_effort"),
  qos_durability_("volatile"),
  qos_depth_(1)
{
    last_frame_time_ = now();
    last_fps_time_ = now();

    // 1. Declare Parameters
    declare_parameter("model_path", "/home/adhithyan/tank_ai_ws/models/tank_detector_v1_best.onnx");
    declare_parameter("confidence_threshold", 0.25);
    declare_parameter("iou_threshold", 0.45);
    declare_parameter("use_gpu", false);
    declare_parameter("publish_debug", true);
    declare_parameter("input_width", 640);
    declare_parameter("input_height", 640);
    declare_parameter("image_topic", "/camera");

    // QoS Config Parameters
    declare_parameter("qos_reliability", "best_effort");
    declare_parameter("qos_durability", "volatile");
    declare_parameter("qos_depth", 1);

    // 2. Fetch parameters
    model_path_ = get_parameter("model_path").as_string();
    confidence_threshold_ = get_parameter("confidence_threshold").as_double();
    iou_threshold_ = get_parameter("iou_threshold").as_double();
    use_gpu_ = get_parameter("use_gpu").as_bool();
    publish_debug_ = get_parameter("publish_debug").as_bool();
    input_width_ = get_parameter("input_width").as_int();
    input_height_ = get_parameter("input_height").as_int();
    image_topic_ = get_parameter("image_topic").as_string();
    qos_reliability_ = get_parameter("qos_reliability").as_string();
    qos_durability_ = get_parameter("qos_durability").as_string();
    qos_depth_ = get_parameter("qos_depth").as_int();

    // 3. Initialize Publishers
    detections_pub_ = create_publisher<messages::msg::DetectionArray>("/targets/detections", 10);
    debug_image_pub_ = create_publisher<sensor_msgs::msg::Image>("/detector/debug_image", 10);
    annotated_image_pub_ = create_publisher<sensor_msgs::msg::Image>("/detector/annotated_image", 10); // visualizer compat
    health_pub_ = create_publisher<messages::msg::HealthStatus>("/health/detector", 10);
    heartbeat_pub_ = create_publisher<messages::msg::Heartbeat>("/heartbeat/detector", 10);
    system_log_pub_ = create_publisher<messages::msg::SystemLog>("/system/logs", 10);
    system_event_pub_ = create_publisher<messages::msg::SystemEvent>("/system/events", 10);

    publishSystemLog(1, "Detector Node initializing... Model: " + model_path_);

    // 4. Initialize Core Pipeline Modules (RAII-safe)
    preprocessor_ = std::make_unique<Preprocessor>(input_width_, input_height_);
    postprocessor_ = std::make_unique<Postprocessor>(confidence_threshold_, iou_threshold_);
    onnx_engine_ = std::make_unique<ONNXEngine>();

    if (model_path_.empty())
    {
        publishSystemLog(3, "Model path is empty! ONNX engine cannot initialize.");
        publishSystemEvent(100, 2, "Perception initialization failed: Missing model");
        error_count_++;
    }
    else
    {
        bool onnx_init_ok = onnx_engine_->init(model_path_, use_gpu_, confidence_threshold_);
        if (!onnx_init_ok)
        {
            publishSystemLog(3, "Failed to load ONNX Runtime session for model: " + model_path_);
            publishSystemEvent(101, 2, "Perception initialization failed: ORT load error");
            error_count_++;
        }
        else
        {
            publishSystemLog(1, "ONNX engine loaded and warmed up successfully.");
        }
    }

    // 5. Configure QoS for Camera Subscriber
    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(qos_depth_));
    if (qos_reliability_ == "reliable")
    {
        sub_qos.reliable();
    }
    else
    {
        sub_qos.best_effort();
    }

    if (qos_durability_ == "transient_local")
    {
        sub_qos.transient_local();
    }
    else
    {
        sub_qos.durability_volatile();
    }

    // 6. Setup Subscriber (binding to imageCallback)
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_,
        sub_qos,
        std::bind(&DetectorNode::imageCallback, this, std::placeholders::_1)
    );

    // 7. Setup 1Hz Diagnostic & Heartbeat Timer
    diagnostic_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        [this]()
        {
            publishHeartbeat();
            publishHealth();
        }
    );

    // 8. Setup parameters modification callback
    parameter_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&DetectorNode::onSetParameters, this, std::placeholders::_1)
    );

    worker_active_ = true;
    worker_thread_ = std::thread(&DetectorNode::workerThreadFunc, this);

    publishSystemLog(1, "Detector Node initialization complete. Listening on " + image_topic_ + ".");
}

DetectorNode::~DetectorNode()
{
    publishSystemLog(1, "Detector Node shutting down.");
    worker_active_ = false;
    worker_cv_.notify_all();
    if (worker_thread_.joinable())
    {
        worker_thread_.join();
    }
}

void DetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    {
        std::lock_guard<std::mutex> lock(worker_mutex_);
        latest_image_msg_ = msg;
    }
    worker_cv_.notify_one();
}

void DetectorNode::workerThreadFunc()
{
    while (worker_active_)
    {
        sensor_msgs::msg::Image::ConstSharedPtr msg;
        {
            std::unique_lock<std::mutex> lock(worker_mutex_);
            worker_cv_.wait(lock, [this]() { return !worker_active_ || latest_image_msg_; });
            if (!worker_active_)
            {
                break;
            }
            msg = latest_image_msg_;
            latest_image_msg_.reset();
        }

        if (!msg)
        {
            continue;
        }

        std::lock_guard<std::mutex> lock(pipeline_mutex_);
        
        uint64_t frame_num = ++processed_frames_count_;
        RCLCPP_INFO(get_logger(), "[FRAME %lu] Camera callback entered", frame_num);

        rclcpp::Time start_time = now();
        last_frame_time_ = start_time;
        camera_active_ = true;

        // Safety checks for received image
        if (!msg || msg->data.empty())
        {
            RCLCPP_WARN(get_logger(), "[FRAME %lu] Received empty image message!", frame_num);
            RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: empty image message", frame_num);
            error_count_++;
            continue;
        }

        // FPS calculation
        frame_counter_++;
        double fps_dt = (start_time - last_fps_time_).seconds();
        if (fps_dt >= 1.0)
        {
            current_fps_ = frame_counter_ / fps_dt;
            frame_counter_ = 0;
            last_fps_time_ = start_time;
        }

        // Convert ROS Image msg to cv::Mat without copying frame data (if possible)
        cv_bridge::CvImageConstPtr cv_ptr;
        try
        {
            cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
        }
        catch (cv_bridge::Exception& e)
        {
            RCLCPP_ERROR(get_logger(), "[FRAME %lu] cv_bridge exception: %s", frame_num, e.what());
            publishSystemLog(3, "cv_bridge image conversion failed: " + std::string(e.what()));
            RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: cv_bridge conversion failed", frame_num);
            error_count_++;
            continue;
        }

        if (cv_ptr->image.empty())
        {
            RCLCPP_ERROR(get_logger(), "[FRAME %lu] Converted image is empty!", frame_num);
            RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: converted image is empty", frame_num);
            error_count_++;
            continue;
        }

        // Execute Preprocessing (aspect-ratio scale, letterbox, normalization, CHW flat conversion)
        std::vector<float> input_tensor;
        PreprocessingInfo info;
        preprocessor_->preprocess(cv_ptr->image, input_tensor, info);

        // Execute ONNX inference
        std::vector<DetectionRaw> raw_detections;
        RCLCPP_INFO(get_logger(), "[FRAME %lu] Inference started", frame_num);
        rclcpp::Time inf_start = now();
        bool inference_success = onnx_engine_->runInference(input_tensor, raw_detections);
        rclcpp::Time inf_end = now();
        RCLCPP_INFO(get_logger(), "[FRAME %lu] Inference completed", frame_num);

        if (!inference_success)
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "[FRAME %lu] ONNX Inference execution failed!", frame_num);
            RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: inference failed", frame_num);
            error_count_++;
            continue;
        }

        // Update inference time metrics
        double inf_time_ms = (inf_end - inf_start).seconds() * 1000.0;
        avg_inference_ms_ = (avg_inference_ms_ == 0.0) ? inf_time_ms : (0.9 * avg_inference_ms_ + 0.1 * inf_time_ms);

        // Execute YOLOv11 NMS and letterbox coordinate scaling
        std::vector<Detection> filtered_detections;
        postprocessor_->process(raw_detections, info, filtered_detections);
        RCLCPP_INFO(get_logger(), "[FRAME %lu] Detection count: %lu", frame_num, filtered_detections.size());

        // Build target detections message
        messages::msg::DetectionArray det_msg;
        det_msg.header.stamp = msg->header.stamp;
        det_msg.header.frame_id = msg->header.frame_id;
        det_msg.interface_version = 1;

        for (const auto& d : filtered_detections)
        {
            messages::msg::Detection det;
            det.header = det_msg.header;
            det.interface_version = 1;
            det.source_id = "camera";
            det.class_id = d.class_id;
            det.class_name = d.class_name;
            det.confidence = d.confidence;
            det.bbox_center_x = d.bbox_center_x;
            det.bbox_center_y = d.bbox_center_y;
            det.bbox_width = d.bbox_width;
            det.bbox_height = d.bbox_height;
            det.has_position = false;
            det.frame_id = msg->header.frame_id.empty() ? "camera_color_optical_frame" : msg->header.frame_id;

            det_msg.detections.push_back(det);
        }

        // Publish detections
        detections_pub_->publish(det_msg);

        // Calculate latency metrics
        rclcpp::Time end_time = now();
        double end_to_end_latency_ms = (end_time - msg->header.stamp).seconds() * 1000.0;
        avg_latency_ms_ = (avg_latency_ms_ == 0.0) ? end_to_end_latency_ms : (0.9 * avg_latency_ms_ + 0.1 * end_to_end_latency_ms);

        // Latch target detection system events
        bool current_detected = !filtered_detections.empty();
        if (current_detected && !target_detected_)
        {
            target_detected_ = true;
            publishSystemEvent(0, 0, "Target detected by camera");
            publishSystemLog(1, "Target detection event published (Event ID 0)");
        }
        else if (!current_detected && target_detected_)
        {
            target_detected_ = false;
            publishSystemEvent(1, 0, "Target detection lost");
            publishSystemLog(1, "Target detection lost event published");
        }

        // Publish debug visualization images
        if (publish_debug_)
        {
            bool has_debug_subs = (debug_image_pub_->get_subscription_count() > 0 || 
                                   annotated_image_pub_->get_subscription_count() > 0);
            if (has_debug_subs)
            {
                cv::Mat debug_frame = cv_ptr->image.clone();

                for (const auto& det : filtered_detections)
                {
                    // Map normalized coords back to debug frame pixel space
                    int w = static_cast<int>(det.bbox_width * debug_frame.cols);
                    int h = static_cast<int>(det.bbox_height * debug_frame.rows);
                    int x1 = static_cast<int>((det.bbox_center_x - det.bbox_width / 2.0f) * debug_frame.cols);
                    int y1 = static_cast<int>((det.bbox_center_y - det.bbox_height / 2.0f) * debug_frame.rows);

                    // Draw bounding box
                    cv::rectangle(debug_frame, cv::Rect(x1, y1, w, h), cv::Scalar(0, 255, 0), 2);

                    // Label string
                    std::string label = det.class_name + ": " + std::to_string(det.confidence).substr(0, 4);
                    cv::putText(debug_frame, label, cv::Point(x1, std::max(y1 - 5, 15)),
                                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
                }

                // Draw performance HUD overlay on bottom left
                std::string hud_text = "FPS: " + std::to_string(current_fps_).substr(0, 4) +
                                       " | INF: " + std::to_string(avg_inference_ms_).substr(0, 4) + "ms" +
                                       " | LAT: " + std::to_string(avg_latency_ms_).substr(0, 4) + "ms";
                cv::putText(debug_frame, hud_text, cv::Point(15, debug_frame.rows - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);

                try
                {
                    auto debug_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", debug_frame).toImageMsg();
                    debug_msg->header.stamp = msg->header.stamp;
                    debug_msg->header.frame_id = msg->header.frame_id;
                    
                    debug_image_pub_->publish(*debug_msg);
                    RCLCPP_INFO(get_logger(), "[FRAME %lu] Debug image published", frame_num);
                    
                    RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image generated", frame_num);
                    // annotated_image_pub_->publish(*debug_msg); // published by tracker_node instead
                    RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: published by tracker_node instead", frame_num);
                }
                catch (cv_bridge::Exception& e)
                {
                    RCLCPP_ERROR(get_logger(), "[FRAME %lu] cv_bridge exception during debug publishing: %s", frame_num, e.what());
                }
            }
            else
            {
                RCLCPP_INFO(get_logger(), "[FRAME %lu] Debug image publication skipped: no subscribers", frame_num);
                RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: no subscribers", frame_num);
            }
        }
        else
        {
            RCLCPP_INFO(get_logger(), "[FRAME %lu] Debug image publication skipped: publish_debug parameter disabled", frame_num);
            RCLCPP_INFO(get_logger(), "[FRAME %lu] Annotated image publication skipped: publish_debug parameter disabled", frame_num);
        }
    }
}

rcl_interfaces::msg::SetParametersResult DetectorNode::onSetParameters(const std::vector<rclcpp::Parameter>& parameters)
{
    std::lock_guard<std::mutex> lock(pipeline_mutex_);
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";

    for (const auto& param : parameters)
    {
        if (param.get_name() == "confidence_threshold")
        {
            confidence_threshold_ = param.as_double();
            if (onnx_engine_)
            {
                onnx_engine_->setConfidenceThreshold(confidence_threshold_);
            }
            if (postprocessor_)
            {
                postprocessor_->setConfidenceThreshold(confidence_threshold_);
            }
            publishSystemLog(1, "Parameter confidence_threshold dynamically updated to: " + std::to_string(confidence_threshold_));
        }
        else if (param.get_name() == "iou_threshold")
        {
            iou_threshold_ = param.as_double();
            if (postprocessor_)
            {
                postprocessor_->setIouThreshold(iou_threshold_);
            }
            publishSystemLog(1, "Parameter iou_threshold dynamically updated to: " + std::to_string(iou_threshold_));
        }
        else if (param.get_name() == "publish_debug")
        {
            publish_debug_ = param.as_bool();
            publishSystemLog(1, "Parameter publish_debug dynamically updated to: " + std::string(publish_debug_ ? "true" : "false"));
        }
    }

    return result;
}

void DetectorNode::publishHeartbeat()
{
    messages::msg::Heartbeat msg;
    msg.header.stamp = now();
    msg.interface_version = 1;
    msg.node_name = "detector";
    msg.sequence_number = heartbeat_seq_++;
    
    heartbeat_pub_->publish(msg);
}

void DetectorNode::publishHealth()
{
    messages::msg::HealthStatus msg;
    msg.header.stamp = now();
    msg.interface_version = 1;
    msg.node_name = "detector";

    // Timeout camera checks
    double time_since_last_frame = (now() - last_frame_time_).seconds();
    camera_active_ = (time_since_last_frame < 2.0);

    msg.alive = camera_active_; // Declare degraded status if camera times out
    
    msg.fps = current_fps_;
    msg.latency_ms = avg_latency_ms_;
    msg.error_count = error_count_;
    msg.cpu_usage = 0.0;
    msg.memory_usage = 0.0;

    health_pub_->publish(msg);

    if (!camera_active_)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, 
                             "Camera stream timed out! No frames received for %.1f seconds.", time_since_last_frame);
    }
}

void DetectorNode::publishSystemEvent(uint32_t event_type, uint32_t target_id, const std::string& description)
{
    messages::msg::SystemEvent msg;
    msg.header.stamp = now();
    msg.interface_version = 1;
    msg.event_type = event_type;
    msg.target_id = target_id;
    msg.source_node = "detector";
    msg.description = description;
    
    system_event_pub_->publish(msg);
}

void DetectorNode::publishSystemLog(uint8_t severity, const std::string& message)
{
    // Log using ROS standard console
    if (severity == 1)
    {
        RCLCPP_INFO(get_logger(), "%s", message.c_str());
    }
    else if (severity == 2)
    {
        RCLCPP_WARN(get_logger(), "%s", message.c_str());
    }
    else if (severity == 3)
    {
        RCLCPP_ERROR(get_logger(), "%s", message.c_str());
    }

    messages::msg::SystemLog msg;
    msg.header.stamp = now();
    msg.interface_version = 1;
    msg.severity = severity;
    msg.node_name = "detector";
    msg.message = message;
    
    system_log_pub_->publish(msg);
}

} // namespace detector
