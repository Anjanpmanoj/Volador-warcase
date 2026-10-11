#pragma once

#include "tracker/itracker.hpp"
#include "tracker/tracker.hpp"
#include "tracker/velocity_estimator.hpp"
#include "tracker/log_manager.hpp"
#include "onnxruntime_cxx_api.h"
#include "opencv2/opencv.hpp"

#include <mutex>
#include <memory>
#include <string>
#include <vector>

namespace tracker
{

class OSTrackTracker : public ITracker
{
public:
    OSTrackTracker(rclcpp::Node* node, LogManager* log_mgr);
    ~OSTrackTracker() override;

    // Copy and assignment are disabled because of the ONNX session resource ownership
    OSTrackTracker(const OSTrackTracker&) = delete;
    OSTrackTracker& operator=(const OSTrackTracker&) = delete;

    /**
     * @brief Configure tracker-specific parameters.
     */
    void init(const std::string& model_path,
              bool use_gpu,
              double confidence_threshold,
              double max_track_age,
              double operator_loss_timeout,
              double kalman_process_noise_std = 0.5,
              double kalman_measurement_noise_std = 0.3,
              double bbox_smoothing_alpha = 0.5,
              double world_gate_m = 8.0,
              bool debug_association = false);

    bool initialize(const TargetDetection& detection,
                    const sensor_msgs::msg::Image::ConstSharedPtr& image) override;

    bool update(const CameraFrame& frame) override;

    void reset() override;

    bool isTracking() const override;

    float confidence() const override;

    TargetState getTargetState() const override;

private:
    // Core helper functions
    cv::Mat cropAndResize(const cv::Mat& image, float cx, float cy, float crop_size, int target_size);
    void preprocessImage(const cv::Mat& bgr_image, std::vector<float>& output_tensor);
    void predictTrack(const rclcpp::Time& stamp);
    void correctKalman(const TargetDetection& detection);

    // ROS Node and Logging references
    rclcpp::Node* node_;
    LogManager* log_mgr_;
    VelocityEstimator velocity_estimator_;

    // Target Track Representation
    Track track_;
    bool is_tracking_{false};

    // Tracking configuration parameters
    double confidence_threshold_{0.35};
    double max_track_age_{2.0};
    double operator_loss_timeout_{10.0};
    double kalman_process_noise_std_{0.5};
    double kalman_measurement_noise_std_{0.3};
    double bbox_smoothing_alpha_{0.5};
    double world_gate_m_{8.0};
    bool debug_association_{false};

    // Tracking State
    cv::Mat template_patch_;
    std::vector<float> template_tensor_;
    
    // Last crop search scale/size tracker
    float template_crop_size_{0.0f};
    float last_img_cx_{0.0f};
    float last_img_cy_{0.0f};

    // ONNX Runtime Environment & Session (RAII managed)
    std::unique_ptr<Ort::Env> env_;
    std::unique_ptr<Ort::Session> session_;
    Ort::SessionOptions session_options_;

    // Tensors Metadata
    std::vector<std::string> input_names_;
    std::vector<std::string> output_names_;
    
    // Tensors Output Mappings (determined dynamically)
    int score_map_idx_{0};
    int size_map_idx_{1};
    int offset_map_idx_{2};

    // Thread safety mutex for ONNX inference session execution
    mutable std::mutex session_mutex_;
};

} // namespace tracker
