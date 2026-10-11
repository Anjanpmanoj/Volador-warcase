#ifndef MISSION_MANAGER_COMMAND_MANAGER_HPP_
#define MISSION_MANAGER_COMMAND_MANAGER_HPP_

class CommandManager
{
public:
  CommandManager();

  void cancelSearch();

  void resumePatrol();

  bool searchCancelled() const;

  bool patrolResumed() const;

private:
  bool search_cancelled_;

  bool patrol_resumed_;
};

#endif
