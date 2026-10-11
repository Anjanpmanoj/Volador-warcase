#include "search/timeout_manager.hpp"

TimeoutManager::TimeoutManager()
{
}

void TimeoutManager::startSearch()
{
  search_start_time_ =
    std::chrono::steady_clock::now();
}

bool TimeoutManager::searchExpired(
  double timeout_seconds)
{
  auto now =
    std::chrono::steady_clock::now();

  double elapsed_time =
    std::chrono::duration<double>(
    now - search_start_time_)
    .count();

  return elapsed_time > timeout_seconds;
}
