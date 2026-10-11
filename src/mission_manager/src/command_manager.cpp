#include "mission_manager/command_manager.hpp"

CommandManager::CommandManager()
{
  search_cancelled_ = false;
  patrol_resumed_ = false;
}

void CommandManager::cancelSearch()
{
  search_cancelled_ = true;
}

void CommandManager::resumePatrol()
{
  patrol_resumed_ = true;
}

bool CommandManager::searchCancelled() const
{
  return search_cancelled_;
}

bool CommandManager::patrolResumed() const
{
  return patrol_resumed_;
}
