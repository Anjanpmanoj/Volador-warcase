// target_selection_publisher.cpp
//
// Standalone operator target selection publisher for the HITL autonomy stack.
//
// Usage:
//   ros2 run operator_interface target_selection_publisher
//       --ros-args -p target_id:=<ID> [-p selected_by:=<source>]
//
// This node publishes a single messages::msg::SelectedTarget message on
// /operator/selected_target and exits cleanly.
//
// It is functionally equivalent to:
//   ros2 topic pub --once /operator/selected_target messages/msg/SelectedTarget
//       "{target_id: <ID>, valid: true, selected_by: 'operator_cli', ...}"
//
// Mission Manager receives the same message regardless of which publisher was used.
// The source is identified via the `selected_by` field for logging, not routing.

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "messages/srv/select_target.hpp"

class TargetSelectionPublisher : public rclcpp::Node
{
public:
  TargetSelectionPublisher()
  : Node("target_selection_publisher")
  {
    // Declare parameters
    declare_parameter<int>("target_id", 0);
    declare_parameter<std::string>("selected_by", "operator_cli");

    const int target_id_param = get_parameter("target_id").as_int();
    const std::string selected_by = get_parameter("selected_by").as_string();

    if (target_id_param < 0) {
      RCLCPP_ERROR(
        get_logger(),
        "target_id parameter must be a non-negative integer (0 for unlock). "
        "Usage: ros2 run operator_interface target_selection_publisher "
        "--ros-args -p target_id:=<ID>");
      rclcpp::shutdown();
      return;
    }

    const auto target_id = static_cast<uint32_t>(target_id_param);

    client_ = create_client<messages::srv::SelectTarget>("/mission/select_target");

    // Small delay to allow node setup, then call service
    timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      [this, target_id, selected_by]() {
        timer_->cancel();  // fire once

        if (!client_->wait_for_service(std::chrono::seconds(2))) {
          RCLCPP_ERROR(get_logger(), "Service /mission/select_target not available!");
          rclcpp::shutdown();
          return;
        }

        auto request = std::make_shared<messages::srv::SelectTarget::Request>();
        request->target_id = target_id;

        if (target_id == 0U) {
          RCLCPP_INFO(get_logger(), "Calling service /mission/select_target with ID 0 (unlock target)...");
        } else {
          RCLCPP_INFO(get_logger(), "Calling service /mission/select_target with ID %u...", target_id);
        }

        client_->async_send_request(
          request,
          [this](rclcpp::Client<messages::srv::SelectTarget>::SharedFuture future) {
            try {
              auto response = future.get();
              if (response->success) {
                RCLCPP_INFO(get_logger(), "Service succeeded: success=true, message=%s", response->message.c_str());
              } else {
                RCLCPP_WARN(get_logger(), "Service rejected request: %s", response->message.c_str());
              }
            } catch (const std::exception& e) {
              RCLCPP_ERROR(get_logger(), "Service call failed: %s", e.what());
            }
            rclcpp::shutdown();
          });
      });
  }

private:
  rclcpp::Client<messages::srv::SelectTarget>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TargetSelectionPublisher>());
  rclcpp::shutdown();
  return 0;
}
