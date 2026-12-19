#pragma once

/**
 * @file TriggerAnalog.hpp
 * @brief KLIPPY-065 — master port of klippy/extras/trigger_analog.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * Wrapper around the MCU `trigger_analog` object plus the SOS-filter
 * coefficient plumbing used by probe_eddy_current.py and
 * load_cell_probe.py.
 *
 * Scipy note: upstream DigitalFilter uses scipy.signal.butter/iirnotch
 * for filter design, short-circuiting through the pre-generated
 * GeneratedSOS table when the (btype, sps/freq, order) key matches.
 * This port ships the same table; misses raise the upstream
 * "DigitalFilter require the SciPy module" config error (identical to
 * upstream on a host without scipy).  The one pre-generated entry
 * covers the probe_eddy_current tap filter (lowpass 25 Hz @ 400 sps,
 * order 4).
 */

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Printer;

// ---------------------------------------------------------------------------
// Fixed-point helpers (upstream module functions)
// ---------------------------------------------------------------------------

/// upstream to_fixed_32(value, frac_bits) — throws OverflowError.
int32_t taToFixed32(double value, int fracBits = 0);
/// upstream calc_frac_bits(values).
int taCalcFracBits(const std::vector<double>& values);

// ---------------------------------------------------------------------------
// DigitalFilter
// ---------------------------------------------------------------------------

/**
 * @brief Upstream trigger_analog.DigitalFilter.  Sections are SOS rows
 * [b0,b1,b2,a0=1,a1,a2]; getInitialState returns zeros (upstream only
 * fills it via setup_initial_state, which no consumer calls).
 */
class TaDigitalFilter {
public:
    TaDigitalFilter(double sps, const std::function<void(const std::string&)>&
                                  cfgError)
        : sps_(sps), cfgError_(cfgError)
    {
    }

    void addHighpass(double highpass, int highpassOrder) {
        addButter(highpass, "highpass", highpassOrder);
    }
    void addLowpass(double lowpass, int lowpassOrder) {
        addButter(lowpass, "lowpass", lowpassOrder);
    }
    /// Upstream add_notch — requires scipy upstream; same here.
    void addNotch(double notchFreq, double notchQuality);
    /// Upstream add_derivative — (1., -1., 0., 1., 0., 0.).
    void addDerivative() {
        sections_.push_back({1., -1., 0., 1., 0., 0.});
    }
    void setupInitialState() {}

    const std::vector<std::array<double, 6>>& getFilterSections() const {
        return sections_;
    }
    /// Upstream get_initial_state — [[0,0]] * n when unset.
    std::vector<std::array<double, 2>> getInitialState() const {
        return std::vector<std::array<double, 2>>(
            sections_.size(), {0., 0.});
    }
    size_t getSize() const { return sections_.size(); }

private:
    void addButter(double frequency, const std::string& btype, int order);

    double sps_;
    std::function<void(const std::string&)> cfgError_;
    std::vector<std::array<double, 6>> sections_;
};

// ---------------------------------------------------------------------------
// MCU_SosFilter
// ---------------------------------------------------------------------------

/**
 * @brief Upstream trigger_analog.MCU_SosFilter — fixed-point SOS filter
 * coefficient/state upload to the MCU `sos_filter` commands.
 */
class TaMcuSosFilter {
public:
    TaMcuSosFilter(Mcu& mcu, uint32_t cmdQueue, int maxSections);

    int getOid() const { return oid_; }

    /// Upstream set_start_state.
    void setStartState(double startValue) { startValue_ = startValue; }
    /// Upstream set_offset_scale.
    void setOffsetScale(int offset, double scale, bool autoOffset = false) {
        offset_ = offset;
        scale_ = scale;
        autoOffset_ = autoOffset;
    }
    /// Upstream set_filter_design.  Stores a copy — upstream keeps the
    /// design object alive via the reference; a by-value copy is the
    /// equivalent lifetime here (TaDigitalFilter is copyable).
    void setFilterDesign(const TaDigitalFilter& design) {
        design_ = design;
    }
    /// Upstream set_filter_design(None) — clears the design so
    /// convert_filter/convert_state produce empty sections.
    void clearFilterDesign() { design_.reset(); }
    /// Upstream reset_filter — coroutine-free; command sends are
    /// fire-and-forget like upstream.
    void resetFilter();

private:
    void buildConfig();
    /// Upstream _calc_coeff_frac_bits.
    void calcCoeffFracBits();
    /// Upstream _convert_filter — returns fixed sections (col 3 omitted).
    std::vector<std::array<int32_t, 5>> convertFilter();
    /// Upstream _convert_state.
    std::vector<std::array<int32_t, 2>> convertState();

    Mcu& mcu_;
    uint32_t cmdQueue_;
    int maxSections_;

    std::optional<TaDigitalFilter> design_;
    int coeffFracBits_ = 0;
    std::vector<double> lastCalcFracBits_;
    double startValue_ = 0.;

    int offset_ = 0;
    double scale_ = 1.;
    bool autoOffset_ = false;

    int oid_ = 0;
    std::optional<McuCommand> setSectionCmd_;
    std::optional<McuCommand> setStateCmd_;
    std::optional<McuCommand> setOffsetScaleCmd_;
    std::optional<McuCommand> setActiveCmd_;
    std::vector<std::optional<std::array<int64_t, 7>>> lastSentCoeffs_;
    std::optional<std::array<int64_t, 5>> lastSentOffsetScale_;
};

// ---------------------------------------------------------------------------
// MCU_trigger_analog — implements the IEndstop surface used by
// PrinterHoming::probingMove (homeStart/homeWait) plus queryEndstop.
// ---------------------------------------------------------------------------

/// Sensor duck type consumed by MCU_trigger_analog (upstream
/// sensor_inst: LDC1612, LoadCell, HX71x, ...).
class ITaSensor {
public:
    virtual ~ITaSensor() = default;
    virtual Mcu* getMcu() = 0;
    virtual void setupTriggerAnalog(int triggerAnalogOid) = 0;
    virtual double getSamplesPerSecond() = 0;
    virtual std::string lookupSensorError(int errorCode) = 0;
};

class McuTriggerAnalog final : public IEndstop {
public:
    static constexpr int kMonitorMax = 3;
    /// Upstream REASON_TRIGGER_ANALOG = COMMS_TIMEOUT + 1.
    static constexpr int kReasonTriggerAnalog = kTrsyncCommsTimeout + 1;

    explicit McuTriggerAnalog(ITaSensor& sensor);

    // -- upstream accessors --------------------------------------------------
    void setupSosFilter(std::unique_ptr<TaMcuSosFilter> sosFilter) {
        sosFilter_ = std::move(sosFilter);
    }
    TaMcuSosFilter* getSosFilter() { return sosFilter_.get(); }
    TriggerDispatch* getDispatch() { return &dispatch_; }
    Mcu* getMcu() { return mcu_; }
    int getOid() const { return oid_; }
    double getLastTriggerTime() const { return lastTriggerTime_; }

    void setTrigger(const std::string& triggerType, int32_t triggerValue) {
        triggerType_ = triggerType;
        triggerValue_ = triggerValue;
    }
    void setRawRange(int32_t rawMin, int32_t rawMax) {
        rawMin_ = rawMin;
        rawMax_ = rawMax;
    }

    // -- IEndstop ------------------------------------------------------------
    void addStepper(TriggerStepper* stepper) override {
        dispatch_.addStepper(stepper);
    }
    std::vector<TriggerStepper*> getSteppers() const override {
        return dispatch_.getSteppers();
    }
    Completion<bool> homeStart(double printTime, double sampleTime,
                               int sampleCount, double restTime,
                               bool triggered = true) override;
    Task<double> homeWait(double homeEndTime) override;
    Task<int> queryEndstop(double printTime) override;

private:
    void buildConfig();
    void resetFilter();
    Task<double> clearHome();

    Printer* printer_ = nullptr;
    ITaSensor* sensor_ = nullptr;
    Mcu* mcu_ = nullptr;
    std::unique_ptr<TaMcuSosFilter> sosFilter_;
    TriggerDispatch dispatch_;
    double lastTriggerTime_ = 0.;

    int32_t rawMin_ = 0;
    int32_t rawMax_ = 0;
    std::optional<std::array<int64_t, 3>> lastRangeArgs_;

    std::string triggerType_ = "unspecified";
    int32_t triggerValue_ = 0;
    std::optional<std::array<int64_t, 3>> lastTriggerArgs_;

    std::map<int, std::string> errorMap_;
    int sensorSpecificError_ = 0;

    int oid_ = 0;
    std::optional<McuCommand> homeCmd_;
    std::optional<McuQueryCommand> queryStateCmd_;
    std::optional<McuCommand> setRawRangeCmd_;
    std::optional<McuCommand> setTriggerCmd_;
};

} // namespace tether::klipper::host
