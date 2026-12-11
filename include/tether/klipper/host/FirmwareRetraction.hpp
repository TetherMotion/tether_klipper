#pragma once

/**
 * @file FirmwareRetraction.hpp
 * @brief KLIPPY-046 — host port of klippy/extras/firmware_retraction.py:
 *        the `[firmware_retraction]` module implementing Marlin/Smoothie/
 *        Reprap-style firmware retraction via G10/G11 plus the
 *        SET_RETRACTION/GET_RETRACTION parameter commands.
 */

#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;

/// Upstream FirmwareRetraction — singleton `[firmware_retraction]`.
class FirmwareRetraction : public PrinterObject {
public:
    explicit FirmwareRetraction(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdSetRetraction(GcodeCommand& gcmd);
    void cmdGetRetraction(GcodeCommand& gcmd);
    void cmdG10(GcodeCommand& gcmd);
    void cmdG11(GcodeCommand& gcmd);

    GcodeDispatch* gcode_ = nullptr;
    double retractLength_ = 0.;
    double retractSpeed_ = 20.;
    double unretractExtraLength_ = 0.;
    double unretractSpeed_ = 10.;
    double unretractLength_ = 0.;
    bool isRetracted_ = false;
};

/// Upstream load_config — registers the `firmware_retraction` module
/// (Singleton; only instantiated for a [firmware_retraction] section).
void registerFirmwareRetractionModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
