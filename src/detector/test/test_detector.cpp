#include <gtest/gtest.h>
#include "rclcpp/rclcpp.hpp"
#include "detector/preprocessor.hpp"
#include "detector/postprocessor.hpp"
#include "detector/types.hpp"

class DetectorTestFixture : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }
};

// 1. PREPROCESSING: Aspect Ratio & Letterboxing
TEST_F(DetectorTestFixture, TestLetterboxPreprocessing)
{
    detector::Preprocessor pm(640, 640);

    // Create a 640x480 BGR frame
    cv::Mat input_frame = cv::Mat::zeros(480, 640, CV_8UC3);
    std::vector<float> output_tensor;
    detector::PreprocessingInfo info;

    pm.preprocess(input_frame, output_tensor, info);

    // Verify original dimensions are captured
    EXPECT_EQ(info.orig_w, 640);
    EXPECT_EQ(info.orig_h, 480);

    // Verify scale factor: min(640/640, 640/480) = min(1.0, 1.333) = 1.0
    EXPECT_NEAR(info.scale, 1.0, 1e-5);

    // Verify padding: new height = 480, pad_y = (640 - 480)/2 = 80
    EXPECT_NEAR(info.pad_x, 0.0, 1e-5);
    EXPECT_NEAR(info.pad_y, 80.0, 1e-5);

    // Verify output tensor shape is 3 * 640 * 640
    EXPECT_EQ(output_tensor.size(), 3U * 640U * 640U);
}

// 2. NO TANK: Empty detections list
TEST_F(DetectorTestFixture, TestNoDetections)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;
    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 480;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 80.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    EXPECT_TRUE(filtered_detections.empty());
}

// 3. LOW CONFIDENCE TARGET: Filtering below threshold
TEST_F(DetectorTestFixture, TestLowConfidenceFiltering)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;
    
    // Detection below threshold (0.15 < 0.25)
    detector::DetectionRaw d_low;
    d_low.class_id = 0;
    d_low.confidence = 0.15f;
    d_low.cx = 320.0f;
    d_low.cy = 240.0f;
    d_low.w = 64.0f;
    d_low.h = 64.0f;
    raw_detections.push_back(d_low);

    // Detection above threshold (0.85 > 0.25)
    detector::DetectionRaw d_high;
    d_high.class_id = 0;
    d_high.confidence = 0.85f;
    d_high.cx = 120.0f;
    d_high.cy = 120.0f;
    d_high.w = 64.0f;
    d_high.h = 64.0f;
    raw_detections.push_back(d_high);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    // Expect only the high confidence detection to be kept
    ASSERT_EQ(filtered_detections.size(), 1U);
    EXPECT_NEAR(filtered_detections[0].confidence, 0.85f, 1e-5);
}

// 4. SINGLE TANK: Standard detection keeps original
TEST_F(DetectorTestFixture, TestSingleTank)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;
    detector::DetectionRaw d;
    d.class_id = 0;
    d.confidence = 0.90f;
    d.cx = 320.0f;
    d.cy = 240.0f;
    d.w = 128.0f;
    d.h = 128.0f;
    raw_detections.push_back(d);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    ASSERT_EQ(filtered_detections.size(), 1U);
    EXPECT_EQ(filtered_detections[0].class_name, "tank");
    EXPECT_NEAR(filtered_detections[0].bbox_center_x, 0.5f, 1e-5);
}

// 5. MULTIPLE TANKS: Separate tanks are both kept
TEST_F(DetectorTestFixture, TestMultipleTanks)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;
    
    // Tank 1 (top-left)
    detector::DetectionRaw t1;
    t1.class_id = 0;
    t1.confidence = 0.80f;
    t1.cx = 128.0f;
    t1.cy = 128.0f;
    t1.w = 64.0f;
    t1.h = 64.0f;
    raw_detections.push_back(t1);

    // Tank 2 (bottom-right)
    detector::DetectionRaw t2;
    t2.class_id = 0;
    t2.confidence = 0.85f;
    t2.cx = 512.0f;
    t2.cy = 512.0f;
    t2.w = 64.0f;
    t2.h = 64.0f;
    raw_detections.push_back(t2);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    // Both tanks should be preserved since they do not overlap
    EXPECT_EQ(filtered_detections.size(), 2U);
}

// 6. PARTIAL OCCLUSION & NMS: Suppress overlapping boxes
TEST_F(DetectorTestFixture, TestPartialOcclusionAndNMS)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;

    // Two heavily overlapping boxes of the same class
    // Box 1: higher confidence (0.95)
    detector::DetectionRaw box1;
    box1.class_id = 0;
    box1.confidence = 0.95f;
    box1.cx = 320.0f;
    box1.cy = 320.0f;
    box1.w = 128.0f;
    box1.h = 128.0f;
    raw_detections.push_back(box1);

    // Box 2: lower confidence (0.60) and highly overlapping (IoU ~ 0.68)
    detector::DetectionRaw box2;
    box2.class_id = 0;
    box2.confidence = 0.60f;
    box2.cx = 330.0f;
    box2.cy = 330.0f;
    box2.w = 128.0f;
    box2.h = 128.0f;
    raw_detections.push_back(box2);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    // NMS should suppress the lower confidence overlapping box (box2)
    ASSERT_EQ(filtered_detections.size(), 1U);
    EXPECT_NEAR(filtered_detections[0].confidence, 0.95f, 1e-5);
}

// 7. EDGE OF FRAME / ROBUSTNESS: Extreme values and clipping verification
TEST_F(DetectorTestFixture, TestInvalidCoordinateHandling)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;

    // Bounding box with negative/invalid width/height
    detector::DetectionRaw d_invalid;
    d_invalid.class_id = 0;
    d_invalid.confidence = 0.90f;
    d_invalid.cx = 320.0f;
    d_invalid.cy = 320.0f;
    d_invalid.w = -64.0f;
    d_invalid.h = 0.0f;
    raw_detections.push_back(d_invalid);

    // Valid bounding box
    detector::DetectionRaw d_valid;
    d_valid.class_id = 0;
    d_valid.confidence = 0.80f;
    d_valid.cx = 320.0f;
    d_valid.cy = 320.0f;
    d_valid.w = 64.0f;
    d_valid.h = 64.0f;
    raw_detections.push_back(d_valid);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    // Only valid detection should be kept, invalid one should return IoU 0 and be ignored or not suppress others
    EXPECT_EQ(filtered_detections.size(), 1U);
}

// 8. SMALL / LARGE TARGETS: Extremes of scale
TEST_F(DetectorTestFixture, TestTargetScales)
{
    detector::Postprocessor ppm(0.25, 0.45);

    std::vector<detector::DetectionRaw> raw_detections;

    // Small target (5x5 pixels in 640x640 -> scale 0.0078)
    detector::DetectionRaw d_small;
    d_small.class_id = 0;
    d_small.confidence = 0.75f;
    d_small.cx = 320.0f;
    d_small.cy = 320.0f;
    d_small.w = 5.0f;
    d_small.h = 5.0f;
    raw_detections.push_back(d_small);

    // Large target (600x600 pixels in 640x640 -> scale 0.9375)
    detector::DetectionRaw d_large;
    d_large.class_id = 0;
    d_large.confidence = 0.80f;
    d_large.cx = 320.0f;
    d_large.cy = 320.0f;
    d_large.w = 600.0f;
    d_large.h = 600.0f;
    raw_detections.push_back(d_large);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::Detection> filtered_detections;
    ppm.process(raw_detections, info, filtered_detections);

    // Both should be preserved
    EXPECT_EQ(filtered_detections.size(), 2U);
}

// 9. FAST MOVING TARGET: Consecutive coordinates changes
TEST_F(DetectorTestFixture, TestFastMovingTarget)
{
    detector::Postprocessor ppm(0.25, 0.45);

    detector::PreprocessingInfo info;
    info.orig_w = 640;
    info.orig_h = 640;
    info.scale = 1.0;
    info.pad_x = 0.0;
    info.pad_y = 0.0;

    std::vector<detector::DetectionRaw> frame1;
    detector::DetectionRaw d1;
    d1.class_id = 0;
    d1.confidence = 0.90f;
    d1.cx = 64.0f;
    d1.cy = 64.0f;
    d1.w = 64.0f;
    d1.h = 64.0f;
    frame1.push_back(d1);

    std::vector<detector::Detection> res1;
    ppm.process(frame1, info, res1);
    ASSERT_EQ(res1.size(), 1U);
    EXPECT_NEAR(res1[0].bbox_center_x, 0.1f, 1e-5);

    std::vector<detector::DetectionRaw> frame2;
    detector::DetectionRaw d2;
    d2.class_id = 0;
    d2.confidence = 0.90f;
    d2.cx = 320.0f; // Moved significantly
    d2.cy = 320.0f;
    d2.w = 64.0f;
    d2.h = 64.0f;
    frame2.push_back(d2);

    std::vector<detector::Detection> res2;
    ppm.process(frame2, info, res2);
    ASSERT_EQ(res2.size(), 1U);
    EXPECT_NEAR(res2[0].bbox_center_x, 0.5f, 1e-5);
}

int main(int argc, char **argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
