#pragma once

#include <vector>
#include <string>
#include "detector/types.hpp"

namespace detector
{

/**
 * @brief Class responsible for mapping detections back to original frames, sorting, 
 *        filtering, and executing Non-Maximum Suppression (NMS).
 */
class Postprocessor
{
public:
    /**
     * @brief Constructor
     * @param confidence_threshold Minimum score to keep a detection
     * @param iou_threshold Overlap threshold for NMS
     */
    Postprocessor(double confidence_threshold, double iou_threshold);

    /**
     * @brief Apply NMS and map box coordinates back to original frame space.
     * @param[in] raw_detections Candidate boxes output by ONNXEngine
     * @param[in] info Letterbox scaling and padding info used to transform coordinates
     * @param[out] filtered_detections Final postprocessed detection structures
     */
    void process(const std::vector<DetectionRaw>& raw_detections,
                 const PreprocessingInfo& info,
                 std::vector<Detection>& filtered_detections);

    /**
     * @brief Update the confidence threshold dynamically.
     * @param threshold New confidence threshold
     */
    void setConfidenceThreshold(double threshold);

    /**
     * @brief Update the IoU threshold dynamically.
     * @param threshold New IoU threshold
     */
    void setIouThreshold(double threshold);

private:
    /**
     * @brief Compute the Intersection-over-Union (IoU) of two candidate bounding boxes.
     * @param d1 First detection candidate
     * @param d2 Second detection candidate
     * @return Float IoU value in range [0.0, 1.0]
     */
    float computeIoU(const DetectionRaw& d1, const DetectionRaw& d2);

    double confidence_threshold_;
    double iou_threshold_;
};

} // namespace detector
