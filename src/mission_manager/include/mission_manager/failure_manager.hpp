#ifndef MISSION_MANAGER_FAILURE_MANAGER_HPP_
#define MISSION_MANAGER_FAILURE_MANAGER_HPP_

class FailureManager
{
public:
  FailureManager();

  void setSearchTimeout();

  void setReacquireFailure();

  bool searchTimedOut() const;

  bool reacquireFailed() const;

private:
  bool search_timeout_;

  bool reacquire_failure_;
};

#endif
