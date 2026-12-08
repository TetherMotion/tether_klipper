#ifndef TETHER_KLIPPER_HOST_MCU_DIGITAL_OUT_HPP
#define TETHER_KLIPPER_HOST_MCU_DIGITAL_OUT_HPP

// MCU_digital_out — port of upstream klippy/mcu.py MCU_digital_out
// (pinned Klipper commit).  A digital output pin object: config-time
// gpio_out_setup plus clock-scheduled queue_digital_out commands.

#include <cstdint>
#include <optional>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class Mcu;

class MCUDigitalOut : public PrinterObject, public IPin {
public:
    MCUDigitalOut(Mcu& mcu, const PinParams& pinParams);

    Mcu* getMcu() const { return &mcu_; }
    Mcu* getMcu() override { return &mcu_; }

    /// Upstream setup_max_duration.
    void setupMaxDuration(double maxDuration) { maxDuration_ = maxDuration; }
    /// Upstream setup_start_value.
    void setupStartValue(bool startValue, bool shutdownValue);
    /// IPin setup_start_value: upstream consumers pass 0./1. floats which
    /// MCU_digital_out coerces with `not not value`.
    void setupStartValue(double startValue,
                         double shutdownValue) override
    {
        setupStartValue(startValue != 0., shutdownValue != 0.);
    }

    /// Upstream _build_config (registered as config callback).
    void buildConfig();

    /// Upstream set_digital(print_time, value).
    void setDigital(double printTime, bool value);
    /// IPin set_digital: `not not value` coercion like upstream.
    void setDigital(double printTime, double value) override
    {
        setDigital(printTime, value != 0.);
    }

private:
    Mcu& mcu_;
    std::optional<int> oid_;
    std::string pin_;
    int invert_ = 0;
    bool startValue_ = false;
    bool shutdownValue_ = false;
    double maxDuration_ = 2.;
    int64_t lastClock_ = 0;
    std::optional<McuCommand> setCmd_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MCU_DIGITAL_OUT_HPP
