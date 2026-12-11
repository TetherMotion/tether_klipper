#pragma once

/**
 * @file TemperatureProbe.hpp
 * @brief Upstream temperature_probe.py — probe temperature sensor,
 * TEMPERATURE_PROBE_CALIBRATE/NEXT/COMPLETE/ABORT drift-calibration
 * commands, and the EddyDriftCompensation helper consumed by
 * [probe_eddy_current].
 */

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/EddyDriftCompensation.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeDispatch;
class Printer;
class PrinterProbe;
class ToolHead;

/// Upstream Polynomial2d — y(x) = c*x^2 + b*x + a.
struct Polynomial2d {
    double a = 0., b = 0., c = 0.;
    double operator()(double x) const { return c * x * x + b * x + a; }
    /// Upstream Polynomial2d.fit — least-squares a + b*x + c*x*x = y.
    static Polynomial2d fit(const std::vector<std::pair<double, double>>& coords);
};

class TemperatureProbe;

/**
 * @brief Upstream EddyDriftCompensation — drift-compensation helper
 * registered on [probe_eddy_current NAME].  Implements the
 * EddyDriftCompensation interface consumed by the eddy probe.
 */
class ProbeDriftCompensation final : public EddyDriftCompensation {
public:
    ProbeDriftCompensation(ConfigWrapper& config, TemperatureProbe& sensor);

    bool isEnabled() const { return enabled_; }
    /// Upstream set_enabled(gcmd).
    void setEnabled(GcodeCommand& gcmd);

    // -- EddyDriftCompensation interface -----------------------------------
    double getTemperature() override;
    void noteZCalibrationStart() override;
    void noteZCalibrationFinish() override;
    double adjustFreq(double freq, double temp) override;
    double unadjustFreq(double freq) override;

    // -- Calibration flow (upstream same-named methods) --------------------
    /// Upstream collect_sample — coroutine form of the blocking
    /// reactor.pause wait loop.
    Task<double> collectSample(const ProbeResult& mpresult,
                               double toolZeroZ,
                               const std::array<double, 3>& speeds);
    void startCalibration();
    /// Upstream finish_calibration(success).
    void finishCalibration(bool success);

    /// Upstream _check_calibration(polynomials, start, end, error=None).
    void checkCalibration(const std::vector<Polynomial2d>& calibration,
                          double startTemp, double endTemp);

private:
    double calcFreq(double freq, double originTemp,
                    double destTemp) const;

    Printer* printer_ = nullptr;
    TemperatureProbe* sensor_ = nullptr;
    std::string name_;
    double calTemp_ = 0.;
    std::vector<Polynomial2d> driftCalibration_;
    std::optional<std::vector<std::vector<std::pair<double, double>>>>
        calibrationSamples_;
    double maxValidTemp_ = 60.;
    double dcMinTemp_ = 0.;
    double minFreq_ = 999999999999.;
    bool enabled_ = false;
    static constexpr size_t kDriftSampleCount = 9;
};

/**
 * @brief Upstream TemperatureProbe — [temperature_probe NAME] sensor and
 * drift-calibration command module.
 */
class TemperatureProbe : public PrinterObject, public ITempSource {
public:
    explicit TemperatureProbe(ConfigWrapper& config);

    // -- ITempSource ---------------------------------------------------------
    std::pair<double, double> getTemp(double eventtime) override;

    // -- PrinterObject -------------------------------------------------------
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;

    /// Upstream _temp_callback.
    void tempCallback(double readTime, double temp);
    /// Upstream is_in_calibration.
    bool isInCalibration() const { return inCalibration_; }
    /// Probe short name (upstream name.split(None, 1)[-1]).
    const std::string& pname() const { return pname_; }

private:
    /// Upstream _collect_sample + _manual_probe_finalize tail —
    /// coroutine form driven by finalizeTask_.
    Task<void> collectAndFinalize(const ProbeResult& mpresult,
                                  double toolZeroZ);
    /// Upstream _auto_probe — coroutine form.
    Task<void> autoProbeTask(GcodeCommand& gcmd);
    /// Upstream _check_kick_next (reactor async callback).
    void checkKickNext(double eventtime);

    Task<void> cmdTemperatureProbeCalibrate(GcodeCommand& gcmd);
    Task<void> cmdTemperatureProbeNext(GcodeCommand& gcmd);
    void cmdTemperatureProbeEnable(GcodeCommand& gcmd);
    void cmdTemperatureProbeComplete(GcodeCommand& gcmd);
    void cmdTemperatureProbeAbort(GcodeCommand& gcmd);

    void finalizeDriftCal(bool success,
                          const std::optional<std::string>& msg = std::nullopt);
    /// Upstream ManualProbeHelper creation shared by CALIBRATE/NEXT.
    void startManualProbe(GcodeCommand& gcmd);
    std::array<double, 3> getSpeeds(const GcodeCommand* gcmd = nullptr);
    void checkHomed();
    void moveToStart();
    void setExtruderTemp(double temp, bool wait = false);
    void setBedTemp(double temp);
    PrinterProbe* getProbe();

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    std::string name_;
    std::string pname_;
    std::optional<double> speed_;
    double horizontalMoveZ_ = 2.;
    double restingZ_ = .4;
    std::optional<std::array<double, 3>> calPos_;
    std::optional<double> calBedTemp_;
    std::optional<double> calExtruderTemp_;
    double calExtruderZ_ = 50.;
    double invSmoothTime_ = 0.5;
    double minTemp_ = -273.15, maxTemp_ = 99999999.9;
    std::shared_ptr<TemperatureSensor> sensor_;
    double lastTempReadTime_ = 0.;
    // (smoothed_temp, measured_min, measured_max)
    std::array<double, 3> lastMeasurement_{0., 99999999., 0.};
    // Calibration state
    std::string method_ = "manual";
    std::shared_ptr<ProbeDriftCompensation> calHelper_;
    double nextAutoTemp_ = 99999999.;
    double targetTemp_ = 0.;
    int expectedCount_ = 0;
    int sampleCount_ = 0;
    bool inCalibration_ = false;
    double step_ = 2.;
    std::optional<double> lastZeroPos_;
    double totalExpansion_ = 0.;
    std::array<double, 3> startPos_{0., 0., 0.};
    /// Keeps detached finalize/auto-probe coroutines alive.
    Task<void> finalizeTask_;
};

/// Upstream temperature_probe.load_config_prefix.
void registerTemperatureProbeModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
