#include "tracker/tracker.hpp"

namespace tracker
{

namespace
{

class PlaceholderTrackerAlgorithm : public TrackerAlgorithm
{
public:
    void init(double, double, int, int) override
    {
    }

    void update(const std::vector<messages::msg::Detection>&,
                const rclcpp::Time&,
                std::vector<Track>&) override
    {
    }
};

}  // namespace

std::unique_ptr<TrackerAlgorithm> createTracker(const std::string& tracker_type)
{
    (void)tracker_type;
    return std::make_unique<PlaceholderTrackerAlgorithm>();
}

}  // namespace tracker
