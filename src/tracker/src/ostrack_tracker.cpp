#include "tracker/ostrack_tracker.hpp"
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/image_encodings.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

namespace tracker
{

OSTrackTracker::OSTrackTracker(rclcpp::Node* node, LogManager* log_mgr)
: node_(node),
  log_mgr_(log_mgr),
  velocity_estimator_(node)
{
}

OSTrackTracker::~OSTrackTracker()
{
}

void OSTrackTracker::init(const std::string& model_path,
                          bool use_gpu,
                          double confidence_threshold,
                          double max_track_age,
                          double operator_loss_timeout,
                          double kalman_process_noise_std,
                          double kalman_measurement_noise_std,
                          double bbox_smoothing_alpha,
                          double world_gate_m,
                          bool debug_association)
{
    confidence_threshold_ = confidence_threshold;
    max_track_age_ = max_track_age;
    operator_loss_timeout_ = operator_loss_timeout;
    kalman_process_noise_std_ = kalman_process_noise_std;
    kalman_measurement_noise_std_ = kalman_measurement_noise_std;
    bbox_smoothing_alpha_ = bbox_smoothing_alpha;
    world_gate_m_ = world_gate_m;
    debug_association_ = debug_association;

    velocity_estimator_.init(5);

    try
    {
        // 1. Initialize ONNX Runtime environment
        env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "ostrack_tracker");

        // 2. Configure session options for low latency
        session_options_.SetIntraOpNumThreads(2);
        session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

        // 3. Select Execution Provider (CUDA with CPU Fallback)
        std::vector<std::string> available_providers = Ort::GetAvailableProviders();
        bool cuda_available = std::find(available_providers.begin(), available_providers.end(), 
                                        "CUDAExecutionProvider") != available_providers.end();

        if (use_gpu && cuda_available)
        {
            try
            {
                std::unordered_map<std::string, std::string> cuda_options;
                cuda_options["device_id"] = "0";
                session_options_.AppendExecutionProvider("CUDA", cuda_options);
                std::cout << "[OSTrackTracker] Successfully loaded CUDA Execution Provider." << std::endl;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[OSTrackTracker] Warning: Failed to load CUDA Execution Provider: " 
                          << e.what() << ". Falling back to CPU." << std::endl;
            }
        }
        else
        {
            std::cout << "[OSTrackTracker] Using CPU Execution Provider (use_gpu requested: " 
                      << (use_gpu ? "true" : "false") << ", CUDA available: " 
                      << (cuda_available ? "true" : "false") << ")" << std::endl;
        }

        // 4. Load the session
        session_ = std::make_unique<Ort::Session>(*env_, model_path.c_str(), session_options_);

        // 5. Query Input and Output tensor names/shapes
        Ort::AllocatorWithDefaultOptions allocator;
        
        size_t num_inputs = session_->GetInputCount();
        input_names_.resize(num_inputs);
        for (size_t i = 0; i < num_inputs; ++i)
        {
            auto name_ptr = session_->GetInputNameAllocated(i, allocator);
            input_names_[i] = std::string(name_ptr.get());
        }

        size_t num_outputs = session_->GetOutputCount();
        output_names_.resize(num_outputs);
        for (size_t i = 0; i < num_outputs; ++i)
        {
            auto name_ptr = session_->GetOutputNameAllocated(i, allocator);
            output_names_[i] = std::string(name_ptr.get());
        }

        // Output Index Mappings
        score_map_idx_ = 0;
        size_map_idx_ = 1;
        offset_map_idx_ = 2;

        for (size_t i = 0; i < output_names_.size(); ++i)
        {
            std::string name = output_names_[i];
            std::transform(name.begin(), name.end(), name.begin(), ::tolower);
            if (name.find("score") != std::string::npos || name.find("cls") != std::string::npos) {
                score_map_idx_ = i;
            } else if (name.find("size") != std::string::npos || name.find("box") != std::string::npos) {
                size_map_idx_ = i;
            } else if (name.find("offset") != std::string::npos || name.find("reg") != std::string::npos) {
                offset_map_idx_ = i;
            }
        }

        std::cout << "[OSTrackTracker] Model loaded successfully: " << model_path << std::endl;
        std::cout << "[OSTrackTracker] Inputs: ";
        for (const auto& name : input_names_) std::cout << "'" << name << "' ";
        std::cout << "\n[OSTrackTracker] Outputs (score=" << score_map_idx_ 
                  << ", size=" << size_map_idx_ << ", offset=" << offset_map_idx_ << "): ";
        for (const auto& name : output_names_) std::cout << "'" << name << "' ";
        std::cout << std::endl;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[OSTrackTracker] Error loading model: " << e.what() << std::endl;
    }
}

cv::Mat OSTrackTracker::cropAndResize(const cv::Mat& image, float cx, float cy, float crop_size, int target_size)
{
    int x1 = std::round(cx - crop_size / 2.0f);
    int y1 = std::round(cy - crop_size / 2.0f);
    int x2 = std::round(cx + crop_size / 2.0f);
    int y2 = std::round(cy + crop_size / 2.0f);

    int img_w = image.cols;
    int img_h = image.rows;

    int pad_left = std::max(0, -x1);
    int pad_top = std::max(0, -y1);
    int pad_right = std::max(0, x2 - img_w);
    int pad_bottom = std::max(0, y2 - img_h);

    int crop_x1 = std::max(0, x1);
    int crop_y1 = std::max(0, y1);
    int crop_x2 = std::min(img_w, x2);
    int crop_y2 = std::min(img_h, y2);

    cv::Mat cropped;
    if (crop_x2 > crop_x1 && crop_y2 > crop_y1) {
        cropped = image(cv::Range(crop_y1, crop_y2), cv::Range(crop_x1, crop_x2));
    } else {
        cropped = cv::Mat::zeros(10, 10, image.type());
    }

    if (pad_left > 0 || pad_top > 0 || pad_right > 0 || pad_bottom > 0) {
        cv::Mat padded;
        cv::copyMakeBorder(cropped, padded, pad_top, pad_bottom, pad_left, pad_right, cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));
        cropped = padded;
    }

    cv::Mat resized;
    cv::resize(cropped, resized, cv::Size(target_size, target_size), 0, 0, cv::INTER_LINEAR);
    return resized;
}

void OSTrackTracker::preprocessImage(const cv::Mat& bgr_image, std::vector<float>& output_tensor)
{
    int size = bgr_image.rows * bgr_image.cols;
    output_tensor.resize(3 * size);

    cv::Mat rgb_image;
    cv::cvtColor(bgr_image, rgb_image, cv::COLOR_BGR2RGB);

    float mean[3] = {0.485f, 0.456f, 0.406f};
    float std[3] = {0.229f, 0.224f, 0.225f};

    float* r_plane = output_tensor.data();
    float* g_plane = output_tensor.data() + size;
    float* b_plane = output_tensor.data() + 2 * size;

    for (int i = 0; i < rgb_image.rows; ++i) {
        const cv::Vec3b* row = rgb_image.ptr<cv::Vec3b>(i);
        for (int j = 0; j < rgb_image.cols; ++j) {
            int idx = i * rgb_image.cols + j;
            r_plane[idx] = (static_cast<float>(row[j][0]) / 255.0f - mean[0]) / std[0];
            g_plane[idx] = (static_cast<float>(row[j][1]) / 255.0f - mean[1]) / std[1];
            b_plane[idx] = (static_cast<float>(row[j][2]) / 255.0f - mean[2]) / std[2];
        }
    }
}

void OSTrackTracker::correctKalman(const TargetDetection& detection)
{
    if (!detection.has_position) return;

    if (!track_.kf.initialized()) {
        track_.kf.init(detection.position_3d.x,
                       detection.position_3d.y,
                       detection.position_3d.z,
                       kalman_process_noise_std_,
                       kalman_measurement_noise_std_);
        return;
    }

    track_.kf.correct(detection.position_3d.x,
                      detection.position_3d.y,
                      detection.position_3d.z,
                      detection.confidence);

    track_.position.x = track_.kf.px();
    track_.position.y = track_.kf.py();
    track_.position.z = track_.kf.pz();
}

void OSTrackTracker::predictTrack(const rclcpp::Time& stamp)
{
    if (!track_.kf.initialized()) return;

    const double dt = (stamp - track_.last_update_time).seconds();
    if (dt > 1.0e-6 && dt < 10.0) {
        track_.kf.predict(dt);

        track_.predicted_position.x = track_.kf.px();
        track_.predicted_position.y = track_.kf.py();
        track_.predicted_position.z = track_.kf.pz();

        if (track_.has_position) {
            track_.position.x = track_.kf.px();
            track_.position.y = track_.kf.py();
            track_.position.z = track_.kf.pz();
        }

        track_.last_update_time = stamp;
    }
}

bool OSTrackTracker::initialize(const TargetDetection& detection,
                                const sensor_msgs::msg::Image::ConstSharedPtr& image)
{
    if (!session_ || !image) {
        std::cerr << "[OSTrackTracker] Cannot initialize: ORT session or image is null!" << std::endl;
        return false;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "OSTrack initialization cv_bridge exception: %s", e.what());
        return false;
    }

    float img_w = cv_ptr->image.cols;
    float img_h = cv_ptr->image.rows;

    float cx = detection.bbox.x * img_w;
    float cy = detection.bbox.y * img_h;
    float w = detection.bbox.width * img_w;
    float h = detection.bbox.height * img_h;

    // Calculate crop size with padding
    float p = (w + h) / 2.0f;
    template_crop_size_ = std::sqrt((w + p) * (h + p));

    // Crop template patch and preprocess
    template_patch_ = cropAndResize(cv_ptr->image, cx, cy, template_crop_size_, 128);
    preprocessImage(template_patch_, template_tensor_);

    // Initialize track
    track_ = Track();
    track_.id = 1;
    track_.class_id = detection.class_id;
    track_.class_name = detection.class_name;
    track_.position = detection.position_3d;
    track_.confidence = detection.confidence;
    track_.bbox_center_x = detection.bbox.x;
    track_.bbox_center_y = detection.bbox.y;
    track_.bbox_width = detection.bbox.width;
    track_.bbox_height = detection.bbox.height;
    track_.smooth_bbox_cx = detection.bbox.x;
    track_.smooth_bbox_cy = detection.bbox.y;
    track_.smooth_bbox_w = detection.bbox.width;
    track_.smooth_bbox_h = detection.bbox.height;
    track_.has_position = detection.has_position;
    track_.confirmed = true;
    track_.total_updates = 1;
    track_.consecutive_hits = 1;
    track_.consecutive_misses = 0;
    track_.start_time = node_->now();
    track_.last_update_time = node_->now();
    track_.last_detection_time = node_->now();
    track_.frame_id = detection.frame_id;
    track_.sensor_source = detection.sensor_source;
    track_.state = TrackState::CONFIRMED;

    if (detection.has_position) {
        track_.position_history.push_back(detection.position_3d);
        track_.time_history.push_back(node_->now());
        track_.kf.init(detection.position_3d.x, detection.position_3d.y, detection.position_3d.z,
                       kalman_process_noise_std_, kalman_measurement_noise_std_);
    }
    track_.confidence_history.push_back(detection.confidence);

    last_img_cx_ = cx;
    last_img_cy_ = cy;
    is_tracking_ = true;

    std::cout << "[OSTrackTracker] Initialized target tracker at (cx=" << cx << ", cy=" << cy 
              << ", w=" << w << ", h=" << h << ") inside crop size=" << template_crop_size_ << std::endl;
    return true;
}

bool OSTrackTracker::update(const CameraFrame& frame)
{
    if (!is_tracking_) return false;

    if (!session_ || !frame.image) {
        std::cerr << "[OSTrackTracker] Cannot update: session or image frame is null!" << std::endl;
        return false;
    }

    predictTrack(frame.timestamp);

    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(frame.image, sensor_msgs::image_encodings::BGR8);
    } catch (cv_bridge::Exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "OSTrack update cv_bridge exception: %s", e.what());
        return false;
    }

    float img_w = cv_ptr->image.cols;
    float img_h = cv_ptr->image.rows;

    // Crop search region centered on last known target center
    float search_crop_size = template_crop_size_ * 2.0f;
    cv::Mat search_patch = cropAndResize(cv_ptr->image, last_img_cx_, last_img_cy_, search_crop_size, 256);

    std::vector<float> search_tensor_data;
    preprocessImage(search_patch, search_tensor_data);

    // Prepare ONNX Runtime Tensors
    Ort::MemoryInfo memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::vector<int64_t> template_shape = {1, 3, 128, 128};
    Ort::Value template_tensor = Ort::Value::CreateTensor<float>(
        memory_info,
        template_tensor_.data(),
        template_tensor_.size(),
        template_shape.data(),
        template_shape.size()
    );

    std::vector<int64_t> search_shape = {1, 3, 256, 256};
    Ort::Value search_tensor = Ort::Value::CreateTensor<float>(
        memory_info,
        search_tensor_data.data(),
        search_tensor_data.size(),
        search_shape.data(),
        search_shape.size()
    );

    std::vector<Ort::Value> ort_inputs;
    ort_inputs.push_back(std::move(template_tensor));
    ort_inputs.push_back(std::move(search_tensor));

    std::vector<const char*> input_name_ptrs;
    for (const auto& name : input_names_) {
        input_name_ptrs.push_back(name.c_str());
    }

    std::vector<const char*> output_name_ptrs;
    for (const auto& name : output_names_) {
        output_name_ptrs.push_back(name.c_str());
    }

    // Run inference inside mutex lock
    std::vector<Ort::Value> output_tensors;
    try
    {
        std::lock_guard<std::mutex> lock(session_mutex_);
        output_tensors = session_->Run(
            Ort::RunOptions{nullptr},
            input_name_ptrs.data(),
            ort_inputs.data(),
            ort_inputs.size(),
            output_name_ptrs.data(),
            output_name_ptrs.size()
        );
    }
    catch (const std::exception& e)
    {
        std::cerr << "[OSTrackTracker] Inference run failed: " << e.what() << std::endl;
        return false;
    }

    if (output_tensors.empty()) {
        std::cerr << "[OSTrackTracker] Empty outputs returned from inference!" << std::endl;
        return false;
    }

    // Parse output tensors
    float* score_map = output_tensors[score_map_idx_].GetTensorMutableData<float>();
    float* size_map = output_tensors[size_map_idx_].GetTensorMutableData<float>();
    float* offset_map = output_tensors[offset_map_idx_].GetTensorMutableData<float>();

    // Locate peak cell in 16x16 grid
    float max_score = -1.0f;
    int max_idx = 0;
    for (int i = 0; i < 256; ++i) {
        if (score_map[i] > max_score) {
            max_score = score_map[i];
            max_idx = i;
        }
    }

    int row = max_idx / 16;
    int col = max_idx % 16;

    const double elapsed = (frame.timestamp - track_.last_detection_time).seconds();

    if (max_score >= confidence_threshold_) {
        // Retrieve width/height scale and offset regression values
        float w_norm = size_map[max_idx];
        float h_norm = size_map[256 + max_idx];
        float dx = offset_map[max_idx];
        float dy = offset_map[256 + max_idx];

        // Compute coordinate values relative to the 256x256 search crop
        float cx_search = (static_cast<float>(col) + dx) * 16.0f;
        float cy_search = (static_cast<float>(row) + dy) * 16.0f;
        float w_search = w_norm * 256.0f;
        float h_search = h_norm * 256.0f;

        // Transform back to the original image coordinate frame
        float scale = search_crop_size / 256.0f;
        float new_cx = last_img_cx_ + (cx_search - 128.0f) * scale;
        float new_cy = last_img_cy_ + (cy_search - 128.0f) * scale;
        float new_w = w_search * scale;
        float new_h = h_search * scale;

        // Clip outputs
        new_cx = std::max(0.0f, std::min(img_w, new_cx));
        new_cy = std::max(0.0f, std::min(img_h, new_cy));
        new_w = std::max(10.0f, std::min(img_w, new_w));
        new_h = std::max(10.0f, std::min(img_h, new_h));

        // Update tracking center
        last_img_cx_ = new_cx;
        last_img_cy_ = new_cy;

        // Create updated TargetDetection
        TargetDetection visual_det;
        visual_det.class_id = track_.class_id;
        visual_det.class_name = track_.class_name;
        visual_det.bbox.x = new_cx / img_w;
        visual_det.bbox.y = new_cy / img_h;
        visual_det.bbox.width = new_w / img_w;
        visual_det.bbox.height = new_h / img_h;
        visual_det.confidence = max_score;
        visual_det.has_position = false;
        visual_det.frame_id = track_.frame_id;
        visual_det.sensor_source = "ostrack";

        // Attempt 3D Ground Projection
        geometry_msgs::msg::TransformStamped transform_world_to_cam;
        bool has_transform = false;
        try {
            if (frame.tf_buffer && frame.tf_buffer->canTransform("world", "camera_color_optical_frame",
                                         frame.timestamp, tf2::durationFromSec(0.02))) {
                transform_world_to_cam = frame.tf_buffer->lookupTransform(
                    "world", "camera_color_optical_frame", frame.timestamp);
                has_transform = true;
            }
        } catch (...) {
            // Ignore TF lookup errors during initialization
        }

        if (has_transform) {
            double FX = 270.0, FY = 270.0, CX = 320.0, CY = 240.0;
            node_->get_parameter("camera.fx", FX);
            node_->get_parameter("camera.fy", FY);
            node_->get_parameter("camera.cx", CX);
            node_->get_parameter("camera.cy", CY);
            const double u = visual_det.bbox.x * 640.0;
            const double v = visual_det.bbox.y * 480.0;
            const double rx = (u - CX) / FX;
            const double ry = (v - CY) / FY;
            const double rz = 1.0;

            const double tx = transform_world_to_cam.transform.translation.x;
            const double ty = transform_world_to_cam.transform.translation.y;
            const double tz = transform_world_to_cam.transform.translation.z;

            tf2::Quaternion q(transform_world_to_cam.transform.rotation.x,
                              transform_world_to_cam.transform.rotation.y,
                              transform_world_to_cam.transform.rotation.z,
                              transform_world_to_cam.transform.rotation.w);
            tf2::Matrix3x3 rot(q);
            tf2::Vector3   r_cam(rx, ry, rz);
            tf2::Vector3   r_world = rot * r_cam;

            if (std::abs(r_world.z()) > 1e-3) {
                const double t = -tz / r_world.z();
                if (t > 0.0) {
                    visual_det.position_3d.x  = tx + t * r_world.x();
                    visual_det.position_3d.y  = ty + t * r_world.y();
                    visual_det.position_3d.z  = 0.0;
                    visual_det.has_position   = true;
                    visual_det.frame_id       = "world";
                }
            }
        }

        // Correct Kalman Filter and update histories
        if (visual_det.has_position) {
            correctKalman(visual_det);
            track_.has_position = true;
        } else {
            if (track_.kf.initialized()) {
                track_.position.x = track_.kf.px();
                track_.position.y = track_.kf.py();
                track_.position.z = track_.kf.pz();
            }
        }

        geometry_msgs::msg::Vector3 fallback_velocity;
        if (!track_.position_history.empty() && !track_.time_history.empty() && visual_det.has_position) {
            const double dt = (frame.timestamp - track_.time_history.back()).seconds();
            if (dt > 1.0e-6) {
                fallback_velocity.x = (visual_det.position_3d.x - track_.position_history.back().x) / dt;
                fallback_velocity.y = (visual_det.position_3d.y - track_.position_history.back().y) / dt;
                fallback_velocity.z = (visual_det.position_3d.z - track_.position_history.back().z) / dt;
            }
        }

        track_.confidence = (track_.confidence_history.empty()) ? visual_det.confidence : (track_.confidence_history.back() * 0.6F) + (visual_det.confidence * 0.4F);
        track_.total_updates += 1U;
        track_.consecutive_hits += 1U;
        track_.consecutive_misses = 0U;
        track_.last_detection_time = frame.timestamp;

        track_.bbox_center_x = visual_det.bbox.x;
        track_.bbox_center_y = visual_det.bbox.y;
        track_.bbox_width    = visual_det.bbox.width;
        track_.bbox_height   = visual_det.bbox.height;

        const float alpha = static_cast<float>(bbox_smoothing_alpha_);
        if (track_.smooth_bbox_cx == 0.0F && track_.smooth_bbox_cy == 0.0F) {
            track_.smooth_bbox_cx = visual_det.bbox.x;
            track_.smooth_bbox_cy = visual_det.bbox.y;
            track_.smooth_bbox_w  = visual_det.bbox.width;
            track_.smooth_bbox_h  = visual_det.bbox.height;
        } else {
            track_.smooth_bbox_cx = alpha * visual_det.bbox.x + (1.0F - alpha) * track_.smooth_bbox_cx;
            track_.smooth_bbox_cy = alpha * visual_det.bbox.y + (1.0F - alpha) * track_.smooth_bbox_cy;
            track_.smooth_bbox_w  = alpha * visual_det.bbox.width    + (1.0F - alpha) * track_.smooth_bbox_w;
            track_.smooth_bbox_h  = alpha * visual_det.bbox.height   + (1.0F - alpha) * track_.smooth_bbox_h;
        }

        if (visual_det.has_position) {
            track_.position_history.push_back(visual_det.position_3d);
            track_.time_history.push_back(frame.timestamp);
            while (track_.position_history.size() > 20U) track_.position_history.pop_front();
            while (track_.time_history.size()     > 20U) track_.time_history.pop_front();

            geometry_msgs::msg::Vector3 kf_vel;
            kf_vel.x = track_.kf.vx();
            kf_vel.y = track_.kf.vy();
            kf_vel.z = track_.kf.vz();
            track_.velocity = (track_.kf.initialized()) ? kf_vel :
                velocity_estimator_.estimateVelocity(track_.position_history, track_.time_history, fallback_velocity);
        }

        track_.confidence_history.push_back(track_.confidence);
        while (track_.confidence_history.size() > 20U) track_.confidence_history.pop_front();

        track_.state = TrackState::CONFIRMED;
        track_.last_update_time = frame.timestamp;
    } else {
        // Tracking score fell below the acceptable confidence threshold!
        track_.consecutive_hits = 0U;
        track_.consecutive_misses += 1U;
        track_.state = TrackState::TEMPORARILY_LOST;

        if (elapsed > operator_loss_timeout_) {
            track_.state = TrackState::DELETED;
            is_tracking_ = false;
            std::cout << "[OSTrackTracker] Tracker State: LOST | Track ID: " << track_.id
                      << " (Deleted after timeout - elapsed=" << elapsed << "s)\n";
        }
    }

    return is_tracking_;
}

void OSTrackTracker::reset()
{
    is_tracking_ = false;
    track_ = Track();
    template_patch_ = cv::Mat();
    template_tensor_.clear();
}

bool OSTrackTracker::isTracking() const
{
    return is_tracking_;
}

float OSTrackTracker::confidence() const
{
    return track_.confidence;
}

TargetState OSTrackTracker::getTargetState() const
{
    TargetState state;
    state.valid = is_tracking_;
    state.track_id = track_.id;
    state.bbox.x = track_.smooth_bbox_cx;
    state.bbox.y = track_.smooth_bbox_cy;
    state.bbox.width = track_.smooth_bbox_w;
    state.bbox.height = track_.smooth_bbox_h;
    state.confidence = track_.confidence;
    state.timestamp = track_.last_update_time;
    state.position = track_.position;
    state.velocity = track_.velocity;

    if (track_.state == TrackState::TEMPORARILY_LOST) {
        state.track_state = 2U; // COASTING
        state.track_state_name = "COASTING";
    } else if (track_.state == TrackState::CONFIRMED) {
        state.track_state = 1U; // CONFIRMED
        state.track_state_name = "CONFIRMED";
    } else {
        state.track_state = 0U; // TENTATIVE
        state.track_state_name = "TENTATIVE";
    }
    return state;
}

} // namespace tracker
