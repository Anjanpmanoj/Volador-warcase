#include "mission_manager/failure_manager.hpp"

FailureManager::FailureManager()
{
  search_timeout_ = false;
  reacquire_failure_ = false;
}

void FailureManager::setSearchTimeout()
{
  search_timeout_ = true;
}

void FailureManager::setReacquireFailure()
{
  reacquire_failure_ = true;
}

bool FailureManager::searchTimedOut() const
{
  return search_timeout_;
}

bool FailureManager::reacquireFailed() const
{
  return reacquire_failure_;
}
