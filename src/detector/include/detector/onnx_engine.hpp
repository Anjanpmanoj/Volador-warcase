#pragma once

#include <vector>
#include <string>
#include <mutex>
#include <memory>
#include "onnxruntime_cxx_api.h"
#include "detector/types.hpp"

namespace detector
{

/**
 * @brief Thread-safe wrapper class for loading an ONNX model and running inference with ONNX Runtime C++.
 */
class ONNXEngine
{
public:
    ONNXEngine();
    ~ONNXEngine();

    // Disable copy constructor and assignment operator to prevent double-free of session resources
    ONNXEngine(const ONNXEngine&) = delete;
    ONNXEngine& operator=(const ONNXEngine&) = delete;

    /**
     * @brief Initialize and load the model.
     * @param model_path Absolute path to the .onnx model file
     * @param use_gpu Flag indicating whether to attempt CUDA GPU acceleration
     * @param confidence_threshold Minimum confidence to early-filter detections
     * @return true if initialization succeeded, false otherwise
     */
    bool init(const std::string& model_path, bool use_gpu, float confidence_threshold);

    /**
     * @brief Run synchronous inference on a preprocessed input tensor.
     * @param[in] input_tensor Planar float vector representing the input image (CHW)
     * @param[out] raw_detections Raw candidate boxes exceeding the confidence threshold
     * @return true if inference execution succeeded, false otherwise
     */
    bool runInference(const std::vector<float>& input_tensor,
                      std::vector<DetectionRaw>& raw_detections);

    /**
     * @brief Dynamically update the confidence threshold used for early output filtering.
     * @param threshold New confidence threshold
     */
    void setConfidenceThreshold(float threshold);

    // Getters for network shapes
    int getInputWidth() const { return input_width_; }
    int getInputHeight() const { return input_height_; }
    const std::vector<int64_t>& getInputShape() const { return input_shape_; }
    const std::vector<int64_t>& getOutputShape() const { return output_shape_; }

private:
    /**
     * @brief Run a dummy inference pass to pre-warm internal allocator structures and compile kernels.
     */
    void warmup();

    // ONNX Runtime environment and session resources (managed by unique_ptr for automatic cleanup)
    std::unique_ptr<Ort::Env> env_;
    std::unique_ptr<Ort::Session> session_;
    Ort::SessionOptions session_options_;

    // Inputs/Outputs specifications
    std::string input_name_;
    std::string output_name_;
    std::vector<int64_t> input_shape_;
    std::vector<int64_t> output_shape_;

    int input_width_{640};
    int input_height_{640};
    int num_classes_{1}; // 1 target class: tank (class 0)
    int num_boxes_{8400};

    float confidence_threshold_{0.25f};

    // Mutex to ensure thread-safety of session execution
    std::mutex session_mutex_;
};

} // namespace detector
