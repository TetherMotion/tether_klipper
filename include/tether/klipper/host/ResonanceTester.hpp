#pragma once
/**
 * @file ResonanceTester.hpp
 * @brief Host port of klippy/extras/resonance_tester.py (pinned Klipper
 *        commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * Upstream command handlers are klippy coroutines; Tether GcodeHandlers
 * are synchronous, so each command validates parameters synchronously and
 * schedules a reactor Task (same pattern as AccelCommandHelper).
 */

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/AccelSensors.hpp"
#include "tether/klipper/host/ShaperCalibrate.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::host {

class Printer;
class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ToolHead;
class InputShaper;
class PrinterConfig;
class ModuleRegistry;

/// Upstream resonance_tester.TestAxis.
class TestAxis {
public:
    /// Upstream TestAxis(axis=name) — unit vibration direction.
    explicit TestAxis(std::string name);
    /// Upstream TestAxis(vib_dir=dir) — name auto-formatted.
    explicit TestAxis(std::array<double, 3> vibDir);

    /// Upstream matches(chip_axis): nonzero dir component whose letter
    /// appears in the chip axis string.
    bool matches(const std::string& chipAxis) const;
    const std::array<double, 3>& getDir() const { return vibDir_; }
    const std::string& getName() const { return name_; }
    /// Upstream get_point(l).
    std::array<double, 3> getPoint(double l) const;

private:
    std::string name_;
    std::array<double, 3> vibDir_{};
};

/// One (time, accel, freq) sample of a generated test sequence
/// (upstream 3-tuple).
struct TestStep {
    double t;
    double accel;
    double freq;
};

/// Upstream VibrationPulseTestGenerator.
class VibrationPulseTestGenerator {
public:
    explicit VibrationPulseTestGenerator(ConfigWrapper& config);

    /// Upstream prepare_test(gcmd, is_z).
    void prepareTest(GcodeCommand& gcmd, bool isZ);
    /// Upstream gen_test.
    std::vector<TestStep> genTest() const;
    /// Upstream get_max_freq (valid after prepare_test).
    double getMaxFreq() const { return freqEnd_; }

private:
    double minFreq_ = 5., maxFreq_ = 135., maxFreqZ_ = 100.;
    double accelPerHz_ = 60., accelPerHzZ_ = 15., hzPerSec_ = 1.;
    // Prepared per-test values.
    double freqStart_ = 0., freqEnd_ = 0.;
    double testAccelPerHz_ = 0., testHzPerSec_ = 0.;
};

/// Upstream SweepingVibrationsTestGenerator.
class SweepingVibrationsTestGenerator {
public:
    explicit SweepingVibrationsTestGenerator(ConfigWrapper& config);

    void prepareTest(GcodeCommand& gcmd, bool isZ);
    std::vector<TestStep> genTest() const;
    double getMaxFreq() const { return vibGen_.getMaxFreq(); }

private:
    VibrationPulseTestGenerator vibGen_;
    double sweepingAccel_ = 400., sweepingAccelZ_ = 50.;
    double sweepingPeriod_ = 1.2;
    // Prepared per-test values.
    double testSweepingAccel_ = 0., testSweepingPeriod_ = 0.;
};

/// Upstream ResonanceTestExecutor.
class ResonanceTestExecutor {
public:
    explicit ResonanceTestExecutor(Printer* printer);

    /// Upstream run_test — coroutine (upstream reactor.pause becomes
    /// reactorSleep).  @p gcmd is a durable command copy.
    Task<void> runTest(const std::vector<TestStep>& testSeq,
                       const TestAxis& axis,
                       const std::shared_ptr<GcodeCommand>& gcmd,
                       bool inputShaping);

private:
    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
};

/// Per-axis result row returned by _run_test (parallel to `axes`).
struct AxisTestResult {
    std::shared_ptr<CalibrationData> data; // null when helper==nullptr
};

/// Upstream ResonanceTester (load_config('resonance_tester')).
class ResonanceTester : public PrinterObject {
public:
    explicit ResonanceTester(ConfigWrapper& config);

    // -- klippy:connect ---------------------------------------------------
    void connect();

    // -- Commands (registered synchronously; work runs as Tasks) ---------
    void cmdTestResonances(GcodeCommand& gcmd);
    void cmdShaperCalibrate(GcodeCommand& gcmd);
    void cmdMeasureAxesNoise(GcodeCommand& gcmd);

    /// Upstream _run_test.
    Task<std::vector<AxisTestResult>>
    runTest(const std::shared_ptr<GcodeCommand>& gcmd,
            const std::vector<TestAxis>& axes,
            ShaperCalibrate* helper, const std::string& nameSuffix,
            const std::optional<std::string>& rawNameSuffix,
            const std::vector<std::shared_ptr<PrinterObject>>* accelChips,
            const std::optional<std::array<double, 3>>& testPoint);

    /// Upstream get_filename.
    std::string getFilename(const std::string& base,
                            const std::string& nameSuffix,
                            const TestAxis* axis = nullptr,
                            const std::optional<std::array<double, 3>>& point =
                                std::nullopt,
                            const std::optional<std::string>& chipName =
                                std::nullopt) const;

    /// Upstream save_calibration_data wrapper.
    std::string saveCalibrationData(
        const std::string& baseName, const std::string& nameSuffix,
        ShaperCalibrate& helper, const TestAxis& axis,
        const CalibrationData& calibrationData,
        const std::vector<CalibrationResult>* allShapers = nullptr,
        const std::optional<std::array<double, 3>>& point = std::nullopt,
        std::optional<double> maxFreq = std::nullopt) const;

    static bool isValidNameSuffix(const std::string& nameSuffix);

private:
    /// Upstream _parse_axis.
    static std::optional<TestAxis> parseAxis(GcodeCommand& gcmd,
                                             const std::string& rawAxis);
    /// Upstream _parse_chips.
    std::vector<std::shared_ptr<PrinterObject>>
    parseChips(GcodeCommand& gcmd, const std::optional<std::string>& chips);
    /// Upstream _get_max_calibration_freq.
    double getMaxCalibrationFreq() const;

    Printer* printer_ = nullptr;
    double moveSpeed_ = 50.;
    SweepingVibrationsTestGenerator generator_;
    ResonanceTestExecutor executor_;
    std::optional<double> maxSmoothing_; // upstream None default
    std::vector<std::array<double, 3>> probePoints_;
    GcodeDispatch* gcode_ = nullptr;

    // (chip_axis_label, chip_name) — upstream accel_chip_names grouping.
    std::vector<std::pair<std::string, std::string>> chipNamePairs_;
    // (chip_axis_label, chip object) — upstream self.accel_chips.
    std::vector<std::pair<std::string, std::shared_ptr<PrinterObject>>>
        accelChips_;
    // Scheduled command tasks (kept alive like AccelCommandHelper).
    std::vector<Task<void>> pendingTasks_;

    void schedule(Task<void> task);
    /// Shared guarded runner for the three commands.
    Task<void> runGuarded(Task<void> task);

    // -- Command coroutines (upstream cmd_* bodies) -------------------------
    Task<void> testResonancesRun(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> shaperCalibrateRun(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> measureAxesNoiseRun(std::shared_ptr<GcodeCommand> gcmd);
};

/// Upstream load_config.
std::shared_ptr<PrinterObject> loadResonanceTester(ConfigWrapper& config);
/// Module registration (called from MotionSupport.cpp).
void registerResonanceTesterModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
