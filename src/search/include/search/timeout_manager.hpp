#pragma once

#include <chrono>

class TimeoutManager
{
public:
  TimeoutManager();

  void startSearch();

  bool searchExpired(
    double timeout_seconds);

private:
  std::chrono::steady_clock::time_point
    search_start_time_;
};
