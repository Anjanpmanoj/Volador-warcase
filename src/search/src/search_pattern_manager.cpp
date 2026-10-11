#include "search/search_pattern_manager.hpp"
#include <cmath>

SearchPatternManager::SearchPatternManager()
{

}

messages::msg::SearchCommand
SearchPatternManager::generateSearchCommand(
  uint32_t target_id,
  const PredictedPosition & prediction,
  float search_radius,
  float timeout_seconds,
  double elapsed_time,
  const std::string & pattern_type)
{
  messages::msg::SearchCommand command;

  command.lost_target_id = target_id;

  double dx = 0.0;
  double dy = 0.0;
  double dz = 0.0;

  if (pattern_type == "circular") {
    // Circular search at radius
    double omega = 0.2;     // angular velocity (rad/s)
    dx = search_radius * std::cos(omega * elapsed_time);
    dy = search_radius * std::sin(omega * elapsed_time);
  } else if (pattern_type == "square") {
    // Expanding square path
    double current_radius = search_radius;
    if (timeout_seconds > 0.0) {
      current_radius = search_radius * (elapsed_time / timeout_seconds);
      if (current_radius > search_radius) {
        current_radius = search_radius;
      }
    }

    double period = 20.0;     // seconds for one full loop
    double phase = std::fmod(elapsed_time, period) / period;     // 0.0 to 1.0

    if (phase < 0.25) {
      double t = phase / 0.25;       // 0.0 to 1.0
      dx = current_radius * (2.0 * t - 1.0);
      dy = current_radius;
    } else if (phase < 0.50) {
      double t = (phase - 0.25) / 0.25;       // 0.0 to 1.0
      dx = current_radius;
      dy = current_radius * (1.0 - 2.0 * t);
    } else if (phase < 0.75) {
      double t = (phase - 0.50) / 0.25;       // 0.0 to 1.0
      dx = current_radius * (1.0 - 2.0 * t);
      dy = -current_radius;
    } else {
      double t = (phase - 0.75) / 0.25;       // 0.0 to 1.0
      dx = -current_radius;
      dy = current_radius * (2.0 * t - 1.0);
    }
  } else {
    // Constant-velocity Archimedean spiral (theta and radius grow with sqrt(time))
    double current_radius = 0.0;
    double theta = 0.0;
    if (timeout_seconds > 0.0 && elapsed_time > 0.0) {
      double norm_time = elapsed_time / timeout_seconds;
      if (norm_time > 1.0) norm_time = 1.0;
      current_radius = search_radius * std::sqrt(norm_time);
      theta = 8.0 * M_PI * std::sqrt(norm_time); // 4 full loops at timeout
    }
    dx = current_radius * std::cos(theta);
    dy = current_radius * std::sin(theta);
  }

  command.last_known_position.x = prediction.x + dx;
  command.last_known_position.y = prediction.y + dy;
  command.last_known_position.z = prediction.z + dz;

  command.search_radius = search_radius;
  command.timeout_seconds = timeout_seconds;

  return command;
}
