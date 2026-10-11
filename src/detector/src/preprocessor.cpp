#include "detector/preprocessor.hpp"
#include <algorithm>
#include <cmath>

namespace detector
{

Preprocessor::Preprocessor(int target_width, int target_height)
: target_width_(target_width),
  target_height_(target_height)
{
}

void Preprocessor::preprocess(const cv::Mat& input_frame, 
                              std::vector<float>& output_tensor, 
                              PreprocessingInfo& info)
{
    if (input_frame.empty())
    {
        output_tensor.clear();
        info = PreprocessingInfo();
        return;
    }

    info.orig_w = input_frame.cols;
    info.orig_h = input_frame.rows;

    // 1. Maintain aspect ratio through letterbox resize
    double scale = std::min(static_cast<double>(target_width_) / info.orig_w, 
                            static_cast<double>(target_height_) / info.orig_h);
    info.scale = scale;

    int new_w = static_cast<int>(std::round(info.orig_w * scale));
    int new_h = static_cast<int>(std::round(info.orig_h * scale));

    cv::resize(input_frame, resized_, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);

    // 2. Padding with standard YOLOv11 gray color (114, 114, 114)
    int pad_w = target_width_ - new_w;
    int pad_h = target_height_ - new_h;

    info.pad_x = pad_w / 2.0;
    info.pad_y = pad_h / 2.0;

    int top = pad_h / 2;
    int bottom = pad_h - top;
    int left = pad_w / 2;
    int right = pad_w - left;

    cv::copyMakeBorder(resized_, padded_, top, bottom, left, right, 
                       cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));

    // 3. Convert color space from BGR to RGB
    cv::cvtColor(padded_, rgb_, cv::COLOR_BGR2RGB);

    // 4. Convert format to CV_32FC3 and normalize pixels to [0.0, 1.0]
    rgb_.convertTo(float_frame_, CV_32FC3, 1.0f / 255.0f);

    // 5. Layout transformation HWC -> CHW (planar layout)
    size_t spatial_size = target_width_ * target_height_;
    size_t channels = 3;
    
    if (output_tensor.size() != channels * spatial_size)
    {
        output_tensor.resize(channels * spatial_size);
    }

    float* output_data = output_tensor.data();
    const float* mat_data = reinterpret_cast<const float*>(float_frame_.data);

    // Cache-friendly copy operation transposing HWC (RGB interleaved) to CHW (planar R, G, B)
    for (size_t i = 0; i < spatial_size; ++i)
    {
        output_data[0 * spatial_size + i] = mat_data[3 * i + 0]; // R plane
        output_data[1 * spatial_size + i] = mat_data[3 * i + 1]; // G plane
        output_data[2 * spatial_size + i] = mat_data[3 * i + 2]; // B plane
    }
}

} // namespace detector
