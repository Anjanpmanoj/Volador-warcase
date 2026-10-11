#pragma once

#include <string>
#include <vector>

namespace detector
{

/**
 * @brief Metadata captured during preprocessing for mapping bounding box coordinates 
 *        back to the original image dimensions.
 */
struct PreprocessingInfo
{
    int orig_w{0};       ///< Original image width
    int orig_h{0};       ///< Original image height
    double scale{1.0};   ///< Scale factor applied to the original image
    double pad_x{0.0};   ///< Horizontal padding offset (pixels)
    double pad_y{0.0};   ///< Vertical padding offset (pixels)
};

/**
 * @brief Raw detection representation directly from ONNX model output tensors.
 */
struct DetectionRaw
{
    float cx;           ///< Center X of bounding box in network coordinate space
    float cy;           ///< Center Y of bounding box in network coordinate space
    float w;            ///< Width of bounding box in network coordinate space
    float h;            ///< Height of bounding box in network coordinate space
    float confidence;   ///< Detection confidence score
    int class_id;       ///< Detected class ID
};

/**
 * @brief Normalized detection representation mapped back to the original image coordinates.
 */
struct Detection
{
    int class_id;               ///< Detected class ID
    std::string class_name;     ///< Mapped class name
    float confidence;           ///< Confidence score
    float bbox_center_x;        ///< Center X (normalized [0.0, 1.0])
    float bbox_center_y;        ///< Center Y (normalized [0.0, 1.0])
    float bbox_width;           ///< Bbox width (normalized [0.0, 1.0])
    float bbox_height;          ///< Bbox height (normalized [0.0, 1.0])
};

} // namespace detector
