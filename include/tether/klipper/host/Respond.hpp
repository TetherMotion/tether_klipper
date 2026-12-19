#pragma once

/**
 * @file Respond.hpp
 * @brief Master 'respond' module — port of klippy/extras/respond.py: the
 * [respond] HostResponder object registering M118 and RESPOND gcode
 * commands that emit prefixed host output lines.
 */

#include <string>

#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;

/**
 * @brief Upstream HostResponder — M118 echoes raw params with the
 * configured prefix; RESPOND formats "<prefix> <msg>" (or "<prefix><msg>"
 * for TYPE=echo_no_space) honoring TYPE/PREFIX/MSG parameters.
 */
class PrinterRespond : public PrinterObject {
public:
    explicit PrinterRespond(ConfigWrapper& config);

private:
    void cmdM118(GcodeCommand& gcmd);
    void cmdRespond(GcodeCommand& gcmd);

    std::string defaultPrefix_;
};

/// Register the 'respond' module (upstream load_config).
void registerRespondModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
