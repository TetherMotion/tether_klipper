#ifndef TETHER_KLIPPER_HOST_MCU_ADC_HPP
#define TETHER_KLIPPER_HOST_MCU_ADC_HPP

// MCU_adc — port of upstream klippy/mcu.py MCU_adc (pinned Klipper
// commit ce7002b).  ADC input pin object: config_analog_in plus a
// periodic query_analog_in MCU command whose analog_in_state responses
// drive a host-side sampling callback.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class Mcu;

/// One ADC sample: (print_time, normalized 0..1 value).
using AdcSample = std::pair<double, double>;
using AdcSampleCallback = std::function<void(const std::vector<AdcSample>&)>;

/**
 * @brief Duck-typed ADC input pin — the upstream `mcu_adc` interface
 * (setup_adc_sample / setup_adc_callback / get_last_value / get_mcu)
 * shared by MCUAdc, adc_scaled's MCU_scaled_adc and ads1x1x's pin
 * objects.  Consumers (thermistor/adc_temperature, temperature_mcu,
 * query_adc) hold this interface rather than MCUAdc concretely.
 */
class AdcPin : public PrinterObject {
public:
    explicit AdcPin(Printer* printer = nullptr) : PrinterObject(printer) {}

    /**
     * Upstream setup_adc_sample(report_time, sample_time=0.,
     * sample_count=1, batch_num=1, minval=0., maxval=1.,
     * range_check_count=0).
     */
    virtual void setupAdcSample(double reportTime, double sampleTime = 0.,
                                int sampleCount = 1, int batchNum = 1,
                                double minval = 0., double maxval = 1.,
                                int rangeCheckCount = 0) = 0;
    /// Upstream setup_adc_callback.
    virtual void setupAdcCallback(AdcSampleCallback cb) = 0;
    /// Upstream get_last_value -> (last_read_time, last_value).
    virtual const AdcSample& getLastValue() const = 0;
    /// Upstream get_mcu.
    virtual Mcu* getMcu() const = 0;
};

class MCUAdc : public AdcPin {
public:
    MCUAdc(Mcu& mcu, const PinParams& pinParams);
    ~MCUAdc() override = default;

    Mcu* getMcu() const override { return &mcu_; }

    /**
     * Upstream setup_adc_sample(report_time, sample_time=0.,
     * sample_count=1, batch_num=1, minval=0., maxval=1.,
     * range_check_count=0).
     */
    void setupAdcSample(double reportTime, double sampleTime = 0.,
                        int sampleCount = 1, int batchNum = 1,
                        double minval = 0., double maxval = 1.,
                        int rangeCheckCount = 0) override;

    /// Upstream setup_adc_callback.
    void setupAdcCallback(AdcSampleCallback cb) override { callback_ = std::move(cb); }

    /// Upstream get_last_value -> (last_read_time, last_value).
    const AdcSample& getLastValue() const override { return lastState_; }

    /// Upstream _build_config (registered as config callback).
    void buildConfig();

private:
    /// Upstream _old_handle_analog_in_state (single-value response).
    void handleOldAnalogInState(const ResponseParams& params);
    /// Upstream _handle_analog_in_state (batched %*s response).
    void handleAnalogInState(const ResponseParams& params);

    Mcu& mcu_;
    std::string pin_;
    double minSample_ = 0., maxSample_ = 0.;
    double sampleTime_ = 0., reportTime_ = 0.;
    int sampleCount_ = 0, batchNum_ = 0, rangeCheckCount_ = 0;
    int64_t reportClock_ = 0;
    AdcSample lastState_{0., 0.};
    std::optional<int> oid_;
    AdcSampleCallback callback_;
    double invMaxAdc_ = 0.;
    /// Keeps the serial response registration alive (upstream
    /// AsyncResponseWrapper semantics).
    std::shared_ptr<AsyncResponseHandle> responseHandle_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MCU_ADC_HPP
