/**
 * @file StepperEnable.cpp
 * @brief KLIPPY-031 — klippy/extras/stepper_enable.py port.
 */

#include "tether/klipper/host/StepperEnable.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

// ---------------------------------------------------------------------------
// EnableTracking
// ---------------------------------------------------------------------------

EnableTracking::EnableTracking(
    MCUStepper* stepper, std::shared_ptr<StepperEnablePin> enable)
    : stepper_(stepper)
    , enable_(std::move(enable))
{
    stepper_->addActiveCallback(
        [this](double printTime) { motorEnable(printTime); });
}

void EnableTracking::motorEnable(double printTime)
{
    if (isEnabled_)
        return;
    for (auto& cb : callbacks_)
        cb(printTime, true);
    enable_->setEnable(printTime);
    isEnabled_ = true;
}

void EnableTracking::motorDisable(double printTime)
{
    if (!isEnabled_)
        return;
    // Enable stepper on future stepper movement
    for (auto& cb : callbacks_)
        cb(printTime, false);
    enable_->setDisable(printTime);
    isEnabled_ = false;
    stepper_->addActiveCallback(
        [this](double t) { motorEnable(t); });
}

// ---------------------------------------------------------------------------
// PrinterStepperEnable
// ---------------------------------------------------------------------------

PrinterStepperEnable::PrinterStepperEnable(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    printer_->registerEventHandler("gcode:request_restart",
                                   [this](const EventArgs&) {
                                       motorOff();
                                       return StatusValue{};
                                   });
    auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
        printer_->lookupObject("gcode", nullptr));
    if (!gcode)
        throw ConfigError("gcode object not available");
    gcode->registerCommand("M18",
                           [this](GcodeCommand& g) { cmdM18(g); });
    gcode->registerCommand("M84",
                           [this](GcodeCommand& g) { cmdM18(g); });
}

std::shared_ptr<StepperEnablePin> PrinterStepperEnable::setupEnablePin(
    const std::optional<std::string>& pin)
{
    if (!pin) {
        // No enable line (stepper always enabled)
        auto enable = std::make_shared<StepperEnablePin>();
        enable->mcuEnable = nullptr;
        enable->enableCount = 9999;
        enable->isDedicated = false;
        return enable;
    }
    auto ppins = std::dynamic_pointer_cast<PrinterPins>(
        printer_->lookupObject("pins"));
    if (!ppins)
        throw ConfigError("pins object not available");
    const PinParams pinParams =
        ppins->lookupPin(*pin, true, false, "stepper_enable");
    const std::string shareName =
        pinParams.chipName + ":" + pinParams.pin;
    auto it = sharedEnablePins_.find(shareName);
    if (it != sharedEnablePins_.end()) {
        // Shared enable line (upstream pin_params['class'])
        it->second->isDedicated = false;
        return it->second;
    }
    auto obj = pinParams.chip->setupPin("digital_out", pinParams);
    auto* mcuEnable = dynamic_cast<MCUDigitalOut*>(obj.get());
    if (!mcuEnable)
        throw ConfigError("setup_pin('digital_out') returned unexpected "
                          "object type");
    mcuEnable->setupMaxDuration(0.);
    auto enable = std::make_shared<StepperEnablePin>();
    enable->owner = obj;
    enable->mcuEnable = mcuEnable;
    enable->enableCount = 0;
    enable->isDedicated = true;
    sharedEnablePins_[shareName] = enable;
    return enable;
}

void PrinterStepperEnable::registerStepper(ConfigWrapper& config,
                                           MCUStepper* stepper)
{
    const std::string name = stepper->getName();
    // Upstream lookup_object('gcode') — config_error if absent.
    auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
        printer_->lookupObject("gcode"));
    if (!gcode)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_STEPPER_ENABLE", "STEPPER", name,
        [this](GcodeCommand& g) { cmdSetStepperEnable(g); },
        "Enable/disable individual stepper by name");
    auto enable =
        setupEnablePin(config.getOr("enable_pin", std::nullopt, true));
    enableLines_[name] =
        std::make_unique<EnableTracking>(stepper, std::move(enable));
}

bool PrinterStepperEnable::setMotorsEnable(
    const std::vector<std::string>& stepperNames, bool enable)
{
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead").get());
    if (!th)
        throw CommandError("toolhead not available");
    // Flush steps to ensure all auto enable callbacks invoked
    th->flushStepGeneration();
    std::optional<double> printTime;
    bool didChange = false;
    for (const auto& stepperName : stepperNames) {
        auto it = enableLines_.find(stepperName);
        // Upstream self.enable_lines[stepper_name] raises KeyError — an
        // internal error (shutdown), not a command error.
        if (it == enableLines_.end())
            throw ConfigError("Unknown stepper '" + stepperName + "'");
        EnableTracking& el = *it->second;
        if (el.isMotorEnabled() == enable)
            continue;
        if (!printTime) {
            // Dwell for sufficient delay from any previous auto enable
            if (!enable)
                th->dwell(kDisableStallTime);
            printTime = th->getLastMoveTime();
        }
        if (enable)
            el.motorEnable(*printTime);
        else
            el.motorDisable(*printTime);
        didChange = true;
    }
    // Dwell to ensure sufficient delay prior to a future auto enable
    if (didChange && !enable)
        th->dwell(kDisableStallTime);
    return didChange;
}

void PrinterStepperEnable::motorOff()
{
    const auto names = getSteppers();
    setMotorsEnable(names, false);
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead").get());
    if (th)
        if (auto* kin = th->getKinematics())
            kin->clearHomingState("xyz");
    printer_->sendEvent("stepper_enable:motor_off");
}

StatusMap PrinterStepperEnable::getStatus(double /*eventtime*/)
{
    StatusMap steppers;
    for (const auto& [name, et] : enableLines_)
        steppers.items[name] = statusBool(et->isMotorEnabled());
    StatusMap res;
    res.items["steppers"] = statusObject(std::move(steppers));
    return res;
}

void PrinterStepperEnable::cmdM18(GcodeCommand& /*gcmd*/)
{
    // Turn off motors
    motorOff();
}

void PrinterStepperEnable::cmdSetStepperEnable(GcodeCommand& gcmd)
{
    const std::string stepperName = gcmd.get("STEPPER");
    const int64_t stepperEnable = gcmd.getInt("ENABLE", 1);
    setMotorsEnable({stepperName}, stepperEnable != 0);
    // Upstream logging.info parity.
    if (stepperEnable != 0)
        printer_->log(stepperName + " has been manually enabled");
    else
        printer_->log(stepperName + " has been manually disabled");
}

EnableTracking& PrinterStepperEnable::lookupEnable(
    const std::string& name)
{
    auto it = enableLines_.find(name);
    if (it == enableLines_.end())
        throw ConfigError("Unknown stepper '" + name + "'");
    return *it->second;
}

std::vector<std::string> PrinterStepperEnable::getSteppers() const
{
    std::vector<std::string> out;
    for (const auto& [name, et] : enableLines_)
        out.push_back(name);
    return out;
}

} // namespace tether::klipper::host
