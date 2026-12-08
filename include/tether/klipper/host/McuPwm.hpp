#ifndef TETHER_KLIPPER_HOST_MCU_PWM_HPP
#define TETHER_KLIPPER_HOST_MCU_PWM_HPP

// MCU_pwm — port of upstream klippy/mcu.py MCU_pwm (pinned Klipper
// commit ce7002b).  PWM-capable pin object: hardware PWM
// (config_pwm_out/queue_pwm_out) or software PWM implemented through
// config_digital_out + set_digital_out_pwm_cycle.

#include <cstdint>
#include <memory>
#include <optional>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class Mcu;

class MCUPwm : public PrinterObject, public IPin {
public:
    MCUPwm(Mcu& mcu, const PinParams& pinParams);

    Mcu* getMcu() const { return &mcu_; }
    Mcu* getMcu() override { return &mcu_; }

    /// Upstream setup_max_duration.
    void setupMaxDuration(double maxDuration) { maxDuration_ = maxDuration; }
    /// Upstream setup_cycle_time(cycle_time, hardware_pwm=False).
    void setupCycleTime(double cycleTime, bool hardwarePwm = false);
    /// Upstream setup_start_value.
    void setupStartValue(double startValue, double shutdownValue);

    /// Upstream next_aligned_print_time(print_time, allow_early=0.).
    double nextAlignedPrintTime(double printTime, double allowEarly = 0.);

    /// Upstream set_pwm(print_time, value).
    void setPwm(double printTime, double value);

    /// Upstream MCU_pwm has no set_digital (AttributeError upstream).
    void setDigital(double printTime, double value) override;

    // -- Test/inspection ---------------------------------------------------
    bool hardwarePwm() const { return hardwarePwm_; }
    double cycleTime() const { return cycleTime_; }
    double maxDuration() const { return maxDuration_; }
    double pwmMax() const { return pwmMax_; }
    double lastValue() const { return lastValue_; }
    int64_t lastClock() const { return lastClock_; }

private:
    /// Upstream _build_config (registered as config callback).
    void buildConfig();

    Mcu& mcu_;
    bool hardwarePwm_ = false;
    double cycleTime_ = 0.100;
    double maxDuration_ = 2.;
    std::optional<int> oid_;
    std::string pin_;
    int invert_ = 0;
    double startValue_ = 0.;
    double shutdownValue_ = 0.;
    int64_t lastClock_ = 0;
    double lastValue_ = 0.;
    double pwmMax_ = 0.;
    std::optional<McuCommand> setCmd_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MCU_PWM_HPP
