#pragma once

#include "opencv2/opencv.hpp"
#include "detector/types.hpp"

namespace detector
{

/**
 * @brief Class responsible for preprocessing camera frames for YOLOv11 ONNX inference.
 */
class Preprocessor
{
public:
    /**
     * @brief Constructor
     * @param target_width Expected width of the model input tensor (e.g., 640)
     * @param target_height Expected height of the model input tensor (e.g., 640)
     */
    Preprocessor(int target_width, int target_height);

    /**
     * @brief Preprocess a camera frame, letterboxing it to the target dimensions and formats.
     * @param[in] input_frame Raw input BGR frame from the camera
     * @param[out] output_tensor Contiguous flat float vector formatted in CHW layout
     * @param[out] info Details of scaling and padding applied (for coordinate restoring)
     */
    void preprocess(const cv::Mat& input_frame, 
                    std::vector<float>& output_tensor, 
                    PreprocessingInfo& info);

private:
    int target_width_;
    int target_height_;

    // Reusable CV Mat buffers to avoid repeated dynamic memory allocations on Jetson Orin Nano
    cv::Mat resized_;
    cv::Mat padded_;
    cv::Mat rgb_;
    cv::Mat float_frame_;
};

} // namespace detector
