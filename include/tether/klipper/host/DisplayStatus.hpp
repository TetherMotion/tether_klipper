#pragma once

/**
 * @file DisplayStatus.hpp
 * @brief Master display_status — port of klippy/extras/display_status.py
 * (KLIPPY-037): M73 progress, M117 message, SET_DISPLAY_TEXT, and the
 * {progress, message} status consumed by Moonraker/Fluidd.
 */

#include <optional>
#include <string>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class ModuleRegistry;
class Printer;

/// Upstream display_status.DisplayStatus — 'display_status' object.
class DisplayStatus : public PrinterObject {
public:
    explicit DisplayStatus(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdM73(GcodeCommand& gcmd);
    void cmdM117(GcodeCommand& gcmd);
    void cmdSetDisplayText(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;

    /// Upstream expire_progress / progress / message.
    double expireProgress_ = 0.;
    std::optional<double> progress_;
    std::optional<std::string> message_;
};

/// Register the 'display_status' module (load_config singleton).
void registerDisplayStatusModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
