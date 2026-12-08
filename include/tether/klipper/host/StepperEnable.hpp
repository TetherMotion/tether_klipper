#ifndef TETHER_KLIPPER_HOST_STEPPER_ENABLE_HPP
#define TETHER_KLIPPER_HOST_STEPPER_ENABLE_HPP

// stepper_enable — port of upstream klippy/extras/stepper_enable.py
// (pinned Klipper commit).

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/McuDigitalOut.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/PrinterStepper.hpp" // StepperRegistrar

namespace tether::klipper::host {

class GcodeCommand;

/// Upstream StepperEnablePin — shared enable-line refcount.  Instances
/// are shared_ptrs: upstream stores the object on the shared pin_params
/// dict ('class' key), so all steppers on one enable line share the
/// same enable_count.
struct StepperEnablePin {
    /// Owning reference to the digital_out object (null for the
    /// always-enabled dummy).
    std::shared_ptr<PrinterObject> owner;
    MCUDigitalOut* mcuEnable = nullptr;
    int enableCount = 0;
    bool isDedicated = true;

    void setEnable(double printTime)
    {
        if (enableCount == 0 && mcuEnable)
            mcuEnable->setDigital(printTime, true);
        ++enableCount;
    }
    void setDisable(double printTime)
    {
        --enableCount;
        if (enableCount == 0 && mcuEnable)
            mcuEnable->setDigital(printTime, false);
    }
};

/// Upstream EnableTracking — per-stepper enable state.
class EnableTracking {
public:
    EnableTracking(MCUStepper* stepper,
                   std::shared_ptr<StepperEnablePin> enable);

    void registerStateCallback(std::function<void(double, bool)> cb)
    {
        callbacks_.push_back(std::move(cb));
    }
    void motorEnable(double printTime);
    void motorDisable(double printTime);
    bool isMotorEnabled() const { return isEnabled_; }
    bool hasDedicatedEnable() const { return enable_->isDedicated; }
    MCUStepper* stepper() const { return stepper_; }

private:
    MCUStepper* stepper_;
    std::shared_ptr<StepperEnablePin> enable_;
    std::vector<std::function<void(double, bool)>> callbacks_;
    bool isEnabled_ = false;
};

/// Upstream DISABLE_STALL_TIME.
inline constexpr double kDisableStallTime = 0.100;

class PrinterStepperEnable : public PrinterObject, public StepperRegistrar {
public:
    explicit PrinterStepperEnable(ConfigWrapper& config);

    void registerStepper(ConfigWrapper& config,
                         MCUStepper* stepper) override;

    /// Upstream set_motors_enable — returns whether any motor changed.
    bool setMotorsEnable(const std::vector<std::string>& stepperNames,
                         bool enable);
    /// Upstream motor_off.
    void motorOff();
    /// Upstream lookup_enable.
    EnableTracking& lookupEnable(const std::string& name);
    /// Upstream get_steppers.
    std::vector<std::string> getSteppers() const;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdM18(GcodeCommand& gcmd);
    void cmdSetStepperEnable(GcodeCommand& gcmd);
    std::shared_ptr<StepperEnablePin>
    setupEnablePin(const std::optional<std::string>& pin);

    Printer* printer_ = nullptr;
    std::map<std::string, std::unique_ptr<EnableTracking>> enableLines_;
    /// Shared enable pins keyed "chipName:pin" (upstream pin_params['class']).
    std::map<std::string, std::shared_ptr<StepperEnablePin>>
        sharedEnablePins_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_STEPPER_ENABLE_HPP
