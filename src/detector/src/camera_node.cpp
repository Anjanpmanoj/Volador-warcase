#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "opencv2/opencv.hpp"
#include "cv_bridge/cv_bridge.h"
#include <vector>
#include <string>
#include <algorithm>

class CameraNode : public rclcpp::Node
{
public:
    CameraNode()
    : Node("camera_node"),
      current_image_idx_(0)
    {
        // Declare parameters
        declare_parameter("camera_mode", "mock");
        declare_parameter("mode", "mock"); // Legacy/compatibility
        declare_parameter("fps", 30.0);
        declare_parameter("video_path", "");
        declare_parameter("images_dir", "");
        declare_parameter("gazebo_image_topic", "/camera/image");

        double fps = get_parameter("fps").as_double();
        std::string param_camera_mode = get_parameter("camera_mode").as_string();
        std::string param_mode = get_parameter("mode").as_string();
        
        // Resolve active mode (fallback to legacy mode if camera_mode is default mock)
        mode_ = param_camera_mode;
        if (mode_ == "mock" && param_mode != "mock")
        {
            mode_ = param_mode;
        }

        video_path_ = get_parameter("video_path").as_string();
        images_dir_ = get_parameter("images_dir").as_string();
        gazebo_image_topic_ = get_parameter("gazebo_image_topic").as_string();

        RCLCPP_INFO(get_logger(), "Starting Camera Node with mode: %s", mode_.c_str());

        if (mode_ == "gazebo")
        {
            // In Gazebo mode, check if the direct ROS bridge publishes directly to /camera
            if (gazebo_image_topic_ == "/camera")
            {
                RCLCPP_INFO(get_logger(), "Gazebo Mode: Direct ROS bridge is publishing to /camera. "
                                          "Disabling internal publishing to avoid duplicates.");
            }
            else
            {
                // Bridge publishes to a different topic, so we subscribe and republish
                image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera", 10);
                
                gazebo_sub_ = create_subscription<sensor_msgs::msg::Image>(
                    gazebo_image_topic_,
                    10,
                    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
                        image_pub_->publish(*msg);
                    });
                
                RCLCPP_INFO(get_logger(), "Gazebo Mode: Subscribed to %s and republishing to /camera",
                            gazebo_image_topic_.c_str());
            }
        }
        else
        {
            // Non-Gazebo mode requires standard internal publishing on /camera
            image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera", 10);

            if (mode_ == "video")
            {
                if (video_path_.empty())
                {
                    RCLCPP_ERROR(get_logger(), "Video mode selected but 'video_path' is empty!");
                }
                else
                {
                    cap_.open(video_path_);
                    if (!cap_.isOpened())
                    {
                        RCLCPP_ERROR(get_logger(), "Failed to open video file: %s", video_path_.c_str());
                    }
                    else
                    {
                        RCLCPP_INFO(get_logger(), "Initialized video playback from: %s", video_path_.c_str());
                    }
                }
            }
            else if (mode_ == "images")
            {
                if (images_dir_.empty())
                {
                    RCLCPP_ERROR(get_logger(), "Images mode selected but 'images_dir' is empty!");
                }
                else
                {
                    // Find all image files
                    std::vector<std::string> patterns = {
                        images_dir_ + "/*.jpg",
                        images_dir_ + "/*.png",
                        images_dir_ + "/*.jpeg",
                        images_dir_ + "/*.JPG",
                        images_dir_ + "/*.PNG",
                        images_dir_ + "/*.JPEG"
                    };
                    for (const auto& pattern : patterns)
                    {
                        std::vector<cv::String> files;
                        cv::glob(pattern, files);
                        for (const auto& f : files)
                        {
                            image_paths_.push_back(f);
                        }
                    }
                    if (image_paths_.empty())
                    {
                        RCLCPP_ERROR(get_logger(), "No images found in directory: %s", images_dir_.c_str());
                    }
                    else
                    {
                        RCLCPP_INFO(get_logger(), "Initialized images sequence with %zu images from: %s", image_paths_.size(), images_dir_.c_str());
                        // Sort paths for chronological order
                        std::sort(image_paths_.begin(), image_paths_.end());
                    }
                }
            }
            else
            {
                RCLCPP_INFO(get_logger(), "Mock Camera Node started (drawing simulated target circle).");
            }

            double interval_ms = 1000.0 / fps;
            timer_ = create_wall_timer(
                std::chrono::duration<double, std::milli>(interval_ms),
                std::bind(&CameraNode::publishFrame, this));

            RCLCPP_INFO(get_logger(), "Camera Node publishing on /camera at %.1f FPS", fps);
        }
    }

private:
    void publishFrame()
    {
        cv::Mat frame;

        if (mode_ == "video" && cap_.isOpened())
        {
            cap_ >> frame;
            if (frame.empty())
            {
                // Loop back to the beginning
                cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
                cap_ >> frame;
            }
        }
        else if (mode_ == "images" && !image_paths_.empty())
        {
            frame = cv::imread(image_paths_[current_image_idx_]);
            current_image_idx_ = (current_image_idx_ + 1) % image_paths_.size();
        }

        // Fallback or Mock mode
        if (frame.empty())
        {
            // Generate mock frame
            frame = cv::Mat(480, 640, CV_8UC3, cv::Scalar(100, 50, 50));
            
            static double time_val = 0.0;
            time_val += 0.033;
            
            // Draw a simulated target point in the image
            int cx = 320 + 100 * std::cos(time_val);
            int cy = 240 + 100 * std::sin(time_val);
            cv::circle(frame, cv::Point(cx, cy), 15, cv::Scalar(0, 0, 255), -1);
        }

        auto msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
        msg->header.stamp = now();
        msg->header.frame_id = "camera_color_optical_frame";

        if (image_pub_)
        {
            image_pub_->publish(*msg);
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr gazebo_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::string mode_;
    std::string video_path_;
    std::string images_dir_;
    std::string gazebo_image_topic_;
    cv::VideoCapture cap_;
    std::vector<std::string> image_paths_;
    size_t current_image_idx_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CameraNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
