#include "detector/onnx_engine.hpp"
#include <iostream>
#include <algorithm>
#include <cmath>

namespace detector
{

ONNXEngine::ONNXEngine()
{
}

ONNXEngine::~ONNXEngine()
{
    // Auto-cleanup happens via unique_ptr scope release
}

bool ONNXEngine::init(const std::string& model_path, bool use_gpu, float confidence_threshold)
{
    confidence_threshold_ = confidence_threshold;

    try
    {
        // 1. Initialize ONNX Runtime environment
        env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "onnx_detector");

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
                std::cout << "[ONNXEngine] Successfully loaded CUDA Execution Provider." << std::endl;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[ONNXEngine] Warning: Failed to load CUDA Execution Provider: " 
                          << e.what() << ". Falling back to CPU." << std::endl;
            }
        }
        else
        {
            std::cout << "[ONNXEngine] Using CPU Execution Provider (use_gpu requested: " 
                      << (use_gpu ? "true" : "false") << ", CUDA available: " 
                      << (cuda_available ? "true" : "false") << ")" << std::endl;
        }

        // 4. Load the session
        session_ = std::make_unique<Ort::Session>(*env_, model_path.c_str(), session_options_);

        // 5. Query Input and Output tensor names/shapes
        Ort::AllocatorWithDefaultOptions allocator;
        
        auto input_name_ptr = session_->GetInputNameAllocated(0, allocator);
        input_name_ = std::string(input_name_ptr.get());

        auto output_name_ptr = session_->GetOutputNameAllocated(0, allocator);
        output_name_ = std::string(output_name_ptr.get());

        // Input tensor description
        Ort::TypeInfo input_type_info = session_->GetInputTypeInfo(0);
        auto input_tensor_info = input_type_info.GetTensorTypeAndShapeInfo();
        input_shape_ = input_tensor_info.GetShape();

        if (input_shape_.size() < 4)
        {
            std::cerr << "[ONNXEngine] Error: Input shape should have at least 4 dimensions [B, C, H, W]" << std::endl;
            return false;
        }
        input_height_ = input_shape_[2];
        input_width_ = input_shape_[3];

        // Output tensor description
        Ort::TypeInfo output_type_info = session_->GetOutputTypeInfo(0);
        auto output_tensor_info = output_type_info.GetTensorTypeAndShapeInfo();
        output_shape_ = output_tensor_info.GetShape();

        if (output_shape_.size() < 3)
        {
            std::cerr << "[ONNXEngine] Error: Output shape should have at least 3 dimensions [B, C, N]" << std::endl;
            return false;
        }
        num_classes_ = output_shape_[1] - 4;
        num_boxes_ = output_shape_[2];

        std::cout << "[ONNXEngine] Model loaded successfully: " << model_path << std::endl;
        std::cout << "[ONNXEngine] Input: name='" << input_name_ << "', shape=[" 
                  << input_shape_[0] << ", " << input_shape_[1] << ", " << input_height_ 
                  << ", " << input_width_ << "]" << std::endl;
        std::cout << "[ONNXEngine] Output: name='" << output_name_ << "', shape=[" 
                  << output_shape_[0] << ", " << output_shape_[1] << ", " << num_boxes_ << "]" << std::endl;

        // 6. Warm-up inference pass
        warmup();

        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ONNXEngine] Error loading model: " << e.what() << std::endl;
        return false;
    }
}

void ONNXEngine::warmup()
{
    std::cout << "[ONNXEngine] Running warm-up inference pass..." << std::endl;
    
    size_t input_size = 3 * input_height_ * input_width_;
    std::vector<float> dummy_input(input_size, 0.0f);
    std::vector<DetectionRaw> dummy_detections;
    
    if (runInference(dummy_input, dummy_detections))
    {
        std::cout << "[ONNXEngine] Warm-up inference completed successfully." << std::endl;
    }
    else
    {
        std::cerr << "[ONNXEngine] Warning: Warm-up inference pass failed." << std::endl;
    }
}

bool ONNXEngine::runInference(const std::vector<float>& input_tensor,
                              std::vector<DetectionRaw>& raw_detections)
{
    if (!session_)
    {
        std::cerr << "[ONNXEngine] Error: ONNX Runtime Session not initialized!" << std::endl;
        return false;
    }

    // Lock the mutex to ensure thread-safe concurrent calls to session_->Run
    std::lock_guard<std::mutex> lock(session_mutex_);

    try
    {
        // Wrap input memory in an ORT value (zero copy)
        Ort::MemoryInfo memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        std::vector<int64_t> input_shape = {1, 3, input_height_, input_width_};

        Ort::Value ort_input_tensor = Ort::Value::CreateTensor<float>(
            memory_info,
            const_cast<float*>(input_tensor.data()),
            input_tensor.size(),
            input_shape.data(),
            input_shape.size()
        );

        const char* input_names[] = {input_name_.c_str()};
        const char* output_names[] = {output_name_.c_str()};

        // Execute inference
        auto output_tensors = session_->Run(
            Ort::RunOptions{nullptr},
            input_names,
            &ort_input_tensor,
            1,
            output_names,
            1
        );

        if (output_tensors.empty())
        {
            std::cerr << "[ONNXEngine] Inference returned empty tensors." << std::endl;
            return false;
        }

        // Parse outputs and filter candidates in-place
        float* output_data = output_tensors[0].GetTensorMutableData<float>();
        
        raw_detections.clear();

        for (int i = 0; i < num_boxes_; ++i)
        {
            // Find class with maximum score
            int best_class_id = -1;
            float max_score = -1.0f;
            
            for (int c = 0; c < num_classes_; ++c)
            {
                float score = output_data[(4 + c) * num_boxes_ + i];
                if (score > max_score)
                {
                    max_score = score;
                    best_class_id = c;
                }
            }

            // Early filtering using confidence threshold
            if (max_score >= confidence_threshold_ && best_class_id >= 0)
            {
                float cx = output_data[0 * num_boxes_ + i];
                float cy = output_data[1 * num_boxes_ + i];
                float w = output_data[2 * num_boxes_ + i];
                float h = output_data[3 * num_boxes_ + i];

                // Coordinate robustness filtering
                if (std::isnan(cx) || std::isnan(cy) || std::isnan(w) || std::isnan(h) || std::isnan(max_score) ||
                    std::isinf(cx) || std::isinf(cy) || std::isinf(w) || std::isinf(h) || std::isinf(max_score) ||
                    w <= 0.0f || h <= 0.0f)
                {
                    continue;
                }

                DetectionRaw raw;
                raw.cx = cx;
                raw.cy = cy;
                raw.w = w;
                raw.h = h;
                raw.confidence = max_score;
                raw.class_id = best_class_id;
                raw_detections.push_back(raw);
            }
        }

        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[ONNXEngine] Exception running inference: " << e.what() << std::endl;
        return false;
    }
}

void ONNXEngine::setConfidenceThreshold(float threshold)
{
    confidence_threshold_ = threshold;
}

} // namespace detector
