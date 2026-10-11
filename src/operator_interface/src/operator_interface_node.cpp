#include "rclcpp/rclcpp.hpp"
#include "operator_interface/target_display_manager.hpp"
#include "operator_interface/selection_manager.hpp"
#include "operator_interface/command_manager.hpp"
#include "operator_interface/event_manager.hpp"
#include "operator_interface/log_manager.hpp"
#include "operator_interface/health_manager.hpp"

class OperatorInterfaceNode : public rclcpp::Node
{
public:
    OperatorInterfaceNode()
    : Node("operator_interface_node")
    {
        declare_parameter("display_refresh_rate", 10.0);
        declare_parameter("selection_timeout", 5.0);
        declare_parameter("history_display_length", 50);
        declare_parameter("event_log_length", 200);

        display_refresh_rate_ =
            get_parameter("display_refresh_rate").as_double();

        selection_timeout_ =
            get_parameter("selection_timeout").as_double();

        history_display_length_ =
            get_parameter("history_display_length").as_int();

        event_log_length_ =
            get_parameter("event_log_length").as_int();

        RCLCPP_INFO(
            get_logger(),
            "Operator Interface parameters loaded successfully");
        
            target_display_manager_ =
                std::make_shared<TargetDisplayManager>(this);

            selection_manager_ =
                std::make_shared<SelectionManager>(this);

            command_manager_ =
                std::make_shared<CommandManager>(this);
            
            event_manager_ =
                std::make_shared<EventManager>(this);
            
            log_manager_ =
                std::make_shared<LogManager>(this);

            health_manager_ =
                std::make_shared<HealthManager>(this);
    }

private:
    double display_refresh_rate_;
    double selection_timeout_;

    int history_display_length_;
    int event_log_length_;
    std::shared_ptr<TargetDisplayManager> target_display_manager_;
    std::shared_ptr<SelectionManager> selection_manager_;
    std::shared_ptr<CommandManager> command_manager_;
    std::shared_ptr<EventManager> event_manager_;
    std::shared_ptr<LogManager> log_manager_;
    std::shared_ptr<HealthManager> health_manager_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<OperatorInterfaceNode>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}