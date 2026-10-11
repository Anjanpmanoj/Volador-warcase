#include "rclcpp/rclcpp.hpp"

#include <map>
#include <mutex>

#include "messages/msg/heartbeat.hpp"
#include "messages/msg/system_event.hpp"
#include "messages/msg/target_history.hpp"
#include "messages/msg/tracked_target_array.hpp"
#include "target_database/age_manager.hpp"
#include "target_database/history_manager.hpp"
#include "target_database/target_store.hpp"
#include "target_database/track_manager.hpp"

namespace target_database
{

class TargetDatabaseNode : public rclcpp::Node
{
public:
    TargetDatabaseNode()
    : Node("target_database_node"),
      track_manager_(target_store_, history_manager_, age_manager_)
    {
        declare_parameter("max_history_length", 100);
        declare_parameter("track_timeout", 10.0);
        declare_parameter("cleanup_rate", 10.0);

        max_history_length_ = get_parameter("max_history_length").as_int();
        track_timeout_ = get_parameter("track_timeout").as_double();

        tracked_targets_sub_ = create_subscription<messages::msg::TrackedTargetArray>(
            "/targets/tracked",
            10,
            std::bind(&TargetDatabaseNode::trackedTargetsCallback, this, std::placeholders::_1));
        target_history_pub_ = create_publisher<messages::msg::TargetHistory>("/targets/history", 10);
        heartbeat_pub_ = create_publisher<messages::msg::Heartbeat>("/heartbeat/target_database", 10);
        system_event_pub_ = create_publisher<messages::msg::SystemEvent>("/system/events", 10);

        heartbeat_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { publishHeartbeat(); });

        const double cleanup_interval_s = 1.0 / get_parameter("cleanup_rate").as_double();
        cleanup_timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                               std::chrono::duration<double>(cleanup_interval_s)),
                                           [this]() { cleanupOldTracks(); });

        RCLCPP_INFO(get_logger(), "Target Database Node initialized.");
    }

private:
    void trackedTargetsCallback(const messages::msg::TrackedTargetArray::SharedPtr msg);
    void publishHeartbeat();
    void cleanupOldTracks();

    TargetStore target_store_;
    HistoryManager history_manager_;
    AgeManager age_manager_;
    TrackManager track_manager_;

    int max_history_length_{100};
    double track_timeout_{10.0};

    rclcpp::Subscription<messages::msg::TrackedTargetArray>::SharedPtr tracked_targets_sub_;
    rclcpp::Publisher<messages::msg::TargetHistory>::SharedPtr target_history_pub_;
    rclcpp::Publisher<messages::msg::Heartbeat>::SharedPtr heartbeat_pub_;
    rclcpp::Publisher<messages::msg::SystemEvent>::SharedPtr system_event_pub_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
    rclcpp::TimerBase::SharedPtr cleanup_timer_;

    std::mutex db_mutex_;
    uint64_t sequence_number_{0U};
    std::map<uint32_t, rclcpp::Time> last_update_times_;
    std::map<uint32_t, rclcpp::Time> track_start_times_;
};

void TargetDatabaseNode::trackedTargetsCallback(const messages::msg::TrackedTargetArray::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(db_mutex_);

    const auto stamp = rclcpp::Time(msg->header.stamp);
    for (const auto& target : msg->targets) {
        const uint32_t id = target.target_id;
        if (!target_store_.hasTrack(id)) {
            TargetRecord record;
            record.track_id = id;
            record.class_id = target.class_id;
            record.position_history.push_back(target.position);
            record.velocity_history.push_back(target.velocity);
            record.confidence_history.push_back(target.confidence);
            record.track_age = 1U;
            record.last_update = stamp;
            track_manager_.createTrack(record);
            track_start_times_[id] = stamp;
        } else {
            auto& record = target_store_.getTrack(id);
            history_manager_.appendPosition(record, target.position);
            history_manager_.appendVelocity(record, target.velocity);
            history_manager_.appendConfidence(record, target.confidence);
            history_manager_.trimHistory(record, static_cast<size_t>(max_history_length_));
            age_manager_.incrementAge(record);
            age_manager_.updateTimestamp(record, stamp);
            track_manager_.updateTrack(record);
        }

        last_update_times_[id] = stamp;

        auto& record = target_store_.getTrack(id);
        messages::msg::TargetHistory history;
        history.header.stamp = msg->header.stamp;
        history.header.frame_id = target.header.frame_id;
        history.interface_version = 1;
        history.target_id = id;
        history.terminated = false;
        history.total_lifetime = static_cast<float>((stamp - track_start_times_[id]).seconds());
        history.history.reserve(record.position_history.size());

        for (size_t index = 0; index < record.position_history.size(); ++index) {
            messages::msg::TrackedTarget sample = target;
            sample.position = record.position_history[index];
            if (index < record.velocity_history.size()) {
                sample.velocity = record.velocity_history[index];
            }
            if (index < record.confidence_history.size()) {
                sample.confidence = record.confidence_history[index];
            }
            history.history.push_back(std::move(sample));
        }

        target_history_pub_->publish(std::move(history));
    }
}

void TargetDatabaseNode::publishHeartbeat()
{
    messages::msg::Heartbeat heartbeat;
    heartbeat.header.stamp = now();
    heartbeat.interface_version = 1;
    heartbeat.node_name = "target_database";
    heartbeat.sequence_number = sequence_number_++;
    heartbeat_pub_->publish(heartbeat);
}

void TargetDatabaseNode::cleanupOldTracks()
{
    std::lock_guard<std::mutex> lock(db_mutex_);

    const auto now_time = now();
    for (auto it = last_update_times_.begin(); it != last_update_times_.end();) {
        const double age_seconds = (now_time - it->second).seconds();
        if (age_seconds <= track_timeout_) {
            ++it;
            continue;
        }

        messages::msg::TargetHistory history;
        history.header.stamp = now_time;
        history.interface_version = 1;
        history.target_id = it->first;
        history.terminated = true;
        if (track_start_times_.count(it->first) > 0U) {
            history.total_lifetime = static_cast<float>((now_time - track_start_times_[it->first]).seconds());
            track_start_times_.erase(it->first);
        }
        target_history_pub_->publish(history);

        track_manager_.removeTrack(it->first);
        it = last_update_times_.erase(it);
    }
}

}  // namespace target_database

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<target_database::TargetDatabaseNode>());
    rclcpp::shutdown();
    return 0;
}
