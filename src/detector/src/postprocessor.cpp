#include "detector/postprocessor.hpp"
#include <algorithm>
#include <cmath>

namespace detector
{

Postprocessor::Postprocessor(double confidence_threshold, double iou_threshold)
: confidence_threshold_(confidence_threshold),
  iou_threshold_(iou_threshold)
{
}

void Postprocessor::process(const std::vector<DetectionRaw>& raw_detections,
                             const PreprocessingInfo& info,
                             std::vector<Detection>& filtered_detections)
{
    filtered_detections.clear();

    if (info.scale <= 0.0 || info.orig_w <= 0 || info.orig_h <= 0)
    {
        return;
    }

    // 1. Filter by confidence and coordinate sanity
    std::vector<DetectionRaw> candidates;
    for (const auto& det : raw_detections)
    {
        if (det.confidence >= confidence_threshold_)
        {
            if (std::isnan(det.cx) || std::isnan(det.cy) || std::isnan(det.w) || std::isnan(det.h) ||
                std::isinf(det.cx) || std::isinf(det.cy) || std::isinf(det.w) || std::isinf(det.h) ||
                det.w <= 0.0f || det.h <= 0.0f)
            {
                continue;
            }
            candidates.push_back(det);
        }
    }

    if (candidates.empty())
    {
        return;
    }

    // 2. Sort by confidence descending
    std::sort(candidates.begin(), candidates.end(),
              [](const DetectionRaw& a, const DetectionRaw& b) {
                  return a.confidence > b.confidence;
              });

    // 3. Apply class-specific Non-Maximum Suppression (NMS)
    std::vector<bool> keep(candidates.size(), true);
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        if (!keep[i]) continue;
        
        for (size_t j = i + 1; j < candidates.size(); ++j)
        {
            if (!keep[j]) continue;

            if (candidates[i].class_id == candidates[j].class_id)
            {
                float iou = computeIoU(candidates[i], candidates[j]);
                if (iou > iou_threshold_)
                {
                    keep[j] = false;
                }
            }
        }
    }

    // 4. Map coordinates back to original frame & normalize
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        if (keep[i])
        {
            double cx_orig = (candidates[i].cx - info.pad_x) / info.scale;
            double cy_orig = (candidates[i].cy - info.pad_y) / info.scale;
            double w_orig = candidates[i].w / info.scale;
            double h_orig = candidates[i].h / info.scale;

            double cx_norm = cx_orig / info.orig_w;
            double cy_norm = cy_orig / info.orig_h;
            double w_norm = w_orig / info.orig_w;
            double h_norm = h_orig / info.orig_h;

            // Clip boundaries to [0.0, 1.0] for safety
            cx_norm = std::max(0.0, std::min(1.0, cx_norm));
            cy_norm = std::max(0.0, std::min(1.0, cy_norm));
            w_norm = std::max(0.0, std::min(1.0, w_norm));
            h_norm = std::max(0.0, std::min(1.0, h_norm));

            Detection det;
            det.class_id = candidates[i].class_id;
            det.class_name = (det.class_id == 0) ? "tank" : "target_" + std::to_string(det.class_id);
            det.confidence = candidates[i].confidence;
            det.bbox_center_x = cx_norm;
            det.bbox_center_y = cy_norm;
            det.bbox_width = w_norm;
            det.bbox_height = h_norm;

            filtered_detections.push_back(det);
        }
    }
}

float Postprocessor::computeIoU(const DetectionRaw& d1, const DetectionRaw& d2)
{
    if (d1.w <= 0.0f || d1.h <= 0.0f || d2.w <= 0.0f || d2.h <= 0.0f)
    {
        return 0.0f;
    }

    float x1_1 = d1.cx - d1.w / 2.0f;
    float x1_2 = d1.cx + d1.w / 2.0f;
    float y1_1 = d1.cy - d1.h / 2.0f;
    float y1_2 = d1.cy + d1.h / 2.0f;

    float x2_1 = d2.cx - d2.w / 2.0f;
    float x2_2 = d2.cx + d2.w / 2.0f;
    float y2_1 = d2.cy - d2.h / 2.0f;
    float y2_2 = d2.cy + d2.h / 2.0f;

    float inter_w = std::max(0.0f, std::min(x1_2, x2_2) - std::max(x1_1, x2_1));
    float inter_h = std::max(0.0f, std::min(y1_2, y2_2) - std::max(y1_1, y2_1));
    float inter_area = inter_w * inter_h;

    float union_area = (d1.w * d1.h) + (d2.w * d2.h) - inter_area;

    if (union_area <= 0.0f) return 0.0f;
    return inter_area / union_area;
}

void Postprocessor::setConfidenceThreshold(double threshold)
{
    confidence_threshold_ = threshold;
}

void Postprocessor::setIouThreshold(double threshold)
{
    iou_threshold_ = threshold;
}

} // namespace detector
