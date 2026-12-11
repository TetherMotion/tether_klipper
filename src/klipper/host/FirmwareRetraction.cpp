// SPDX-License-Identifier: Apache-2.0 OR MIT
// FirmwareRetraction.cpp — host port of klippy/extras/
// firmware_retraction.py (KLIPPY-046)

#include "tether/klipper/host/FirmwareRetraction.hpp"

#include <format>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

FirmwareRetraction::FirmwareRetraction(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    // Upstream config.getfloat bounds: minval is inclusive.
    retractLength_ = config
                         .getFloatOr("retract_length",
                                     std::optional<double>(0.), 0.)
                         .value_or(0.);
    retractSpeed_ = config
                        .getFloatOr("retract_speed",
                                    std::optional<double>(20.), 1.)
                        .value_or(20.);
    unretractExtraLength_ =
        config.getFloatOr("unretract_extra_length",
                          std::optional<double>(0.), 0.)
            .value_or(0.);
    unretractSpeed_ = config
                          .getFloatOr("unretract_speed",
                                      std::optional<double>(10.), 1.)
                          .value_or(10.);
    unretractLength_ = retractLength_ + unretractExtraLength_;
    isRetracted_ = false;

    // Upstream: gcode = printer.lookup_object('gcode')
    auto gcodeObj = getPrinter()->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (gcode_ == nullptr)
        throw ConfigError("firmware_retraction requires the 'gcode' object");

    gcode_->registerCommand(
        "SET_RETRACTION",
        [this](GcodeCommand& gcmd) { cmdSetRetraction(gcmd); },
        false, "Set firmware retraction parameters");
    gcode_->registerCommand(
        "GET_RETRACTION",
        [this](GcodeCommand& gcmd) { cmdGetRetraction(gcmd); },
        false, "Report firmware retraction parameters");
    gcode_->registerCommand(
        "G10", [this](GcodeCommand& gcmd) { cmdG10(gcmd); });
    gcode_->registerCommand(
        "G11", [this](GcodeCommand& gcmd) { cmdG11(gcmd); });
}

StatusMap FirmwareRetraction::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["retract_length"] = statusDouble(retractLength_);
    res.items["retract_speed"] = statusDouble(retractSpeed_);
    res.items["unretract_extra_length"] =
        statusDouble(unretractExtraLength_);
    res.items["unretract_speed"] = statusDouble(unretractSpeed_);
    return res;
}

void FirmwareRetraction::cmdSetRetraction(GcodeCommand& gcmd)
{
    retractLength_ = gcmd.getFloat(
        "RETRACT_LENGTH", retractLength_, 0.);
    retractSpeed_ =
        gcmd.getFloat("RETRACT_SPEED", retractSpeed_, 1.);
    unretractExtraLength_ = gcmd.getFloat(
        "UNRETRACT_EXTRA_LENGTH", unretractExtraLength_, 0.);
    unretractSpeed_ =
        gcmd.getFloat("UNRETRACT_SPEED", unretractSpeed_, 1.);
    unretractLength_ = retractLength_ + unretractExtraLength_;
    isRetracted_ = false;
}

void FirmwareRetraction::cmdGetRetraction(GcodeCommand& gcmd)
{
    // Upstream gcmd.respond_info: log + "// " console response.
    gcmd.responder()->respondInfo(std::format(
        "RETRACT_LENGTH={:.5f} RETRACT_SPEED={:.5f} "
        "UNRETRACT_EXTRA_LENGTH={:.5f} UNRETRACT_SPEED={:.5f}",
        retractLength_, retractSpeed_, unretractExtraLength_,
        unretractSpeed_));
}

void FirmwareRetraction::cmdG10(GcodeCommand& /*gcmd*/)
{
    if (isRetracted_)
        return;
    // Upstream: "G1 E-%.5f F%d" % (retract_length, retract_speed*60)
    // — Python %d truncates the float feed like int().
    const int feed = static_cast<int>(retractSpeed_ * 60.);
    gcode_->runScriptFromCommand(std::format(
        "SAVE_GCODE_STATE NAME=_retract_state\n"
        "G91\n"
        "G1 E-{:.5f} F{}\n"
        "RESTORE_GCODE_STATE NAME=_retract_state",
        retractLength_, feed));
    isRetracted_ = true;
}

void FirmwareRetraction::cmdG11(GcodeCommand& /*gcmd*/)
{
    if (!isRetracted_)
        return;
    const int feed = static_cast<int>(unretractSpeed_ * 60.);
    gcode_->runScriptFromCommand(std::format(
        "SAVE_GCODE_STATE NAME=_retract_state\n"
        "G91\n"
        "G1 E{:.5f} F{}\n"
        "RESTORE_GCODE_STATE NAME=_retract_state",
        unretractLength_, feed));
    isRetracted_ = false;
}

void registerFirmwareRetractionModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "firmware_retraction", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<FirmwareRetraction>(config);
        });
}

} // namespace tether::klipper::host
