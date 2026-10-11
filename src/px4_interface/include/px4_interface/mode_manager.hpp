#pragma once

#include <string>

namespace px4_interface
{

class ModeManager
{
public:

    ModeManager();

    void setMode(const std::string& mode);

    std::string getMode() const;

    void setArmed(bool armed);

    bool isArmed() const;

private:

    std::string mode_;

    bool armed_;
};

} // namespace px4_interface
