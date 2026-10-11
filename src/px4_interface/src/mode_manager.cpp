#include "px4_interface/mode_manager.hpp"

namespace px4_interface
{

ModeManager::ModeManager()
: mode_("MANUAL"), armed_(false)
{
}

void ModeManager::setMode(const std::string& mode)
{
    mode_ = mode;
}

std::string ModeManager::getMode() const
{
    return mode_;
}

void ModeManager::setArmed(bool armed)
{
    armed_ = armed;
}

bool ModeManager::isArmed() const
{
    return armed_;
}

} // namespace px4_interface
