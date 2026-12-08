#pragma once

/**
 * @file BedLeveling.hpp
 * @brief KLIPPY-043 — host ports of the Klipper bed-leveling extras
 *        (pinned upstream commit ce7002b):
 *
 *        - bed_tilt.py        -> BedTilt (+ BedTiltCalibrate)
 *        - bed_screws.py      -> BedScrews
 *        - screws_tilt_adjust.py -> ScrewsTiltAdjust
 *        - z_tilt.py          -> ZTilt (+ shared ZAdjustHelper /
 *                                ZAdjustStatus / RetryHelper also used
 *                                by quad_gantry_level.py)
 *        - quad_gantry_level.py -> QuadGantryLevel
 *        - skew_correction.py -> PrinterSkew
 *
 * Coroutine mapping follows the Probe port (KLIPPY-036): command bodies
 * that probe run as detached reactor Tasks on a durable GcodeCommand,
 * wrapped so async CommandErrors are reported like upstream gcmd.error.
 * BedScrews is fully synchronous (manual_move only queues trapq moves).
 *
 * SAVE_CONFIG integration: config writes go through
 * PrinterConfig::autosave() (upstream configfile.set/remove_section),
 * matching the HeaterModules pid_calibrate pattern.
 *
 * skew_correction note: like upstream it chains onto whatever transform
 * gcode_move currently has (set_move_transform(force=True) returns the
 * previous transform, which becomes its next_transform).  Only ONE
 * transform slot exists upstream — if bed_mesh/bed_tilt/exclude_object
 * also install a transform, load order decides the chain; a non-force
 * set_move_transform on an occupied slot raises ConfigError exactly like
 * upstream.
 */

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp" // Coord, MoveTransform
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GCodeMove;
class GcodeCommand;
class GcodeDispatch;
class MCUStepper;
class Printer;
class ProbePointsHelper;
class ToolHead;
struct ProbeResult;

// ---------------------------------------------------------------------------
// Shared z_tilt.py helpers (also used by quad_gantry_level.py)
// ---------------------------------------------------------------------------

/// Upstream mathutil.solve_linear_equations (normal equations +
/// gaussian_solve).  Returns disengaged where upstream returns None.
std::optional<std::vector<std::vector<double>>> solveLinearEquations(
    const std::vector<std::vector<double>>& eqs,
    const std::vector<std::vector<double>>& ans,
    bool allowUnderdetermined = false);

/**
 * @brief Upstream z_tilt.ZAdjustHelper — moves each Z-axis stepper in
 * turn (detaching the others' trapq) so the Z gantry/bed screws match
 * the requested per-stepper adjustments.
 */
class ZAdjustHelper {
public:
    ZAdjustHelper(ConfigWrapper& config, size_t zCount);

    /// Upstream adjust_steppers(adjustments, speed).
    void adjustSteppers(const std::vector<double>& adjustments,
                        double speed);

private:
    /// Upstream handle_connect (klippy:connect).
    void handleConnect();

    Printer* printer_ = nullptr;
    std::string name_;
    size_t zCount_ = 0;
    std::vector<MCUStepper*> zSteppers_;
};

/**
 * @brief Upstream z_tilt.ZAdjustStatus — tracks whether the last
 * adjustment sequence completed without a retry, reset on
 * stepper_enable:motor_off.
 */
class ZAdjustStatus {
public:
    explicit ZAdjustStatus(Printer& printer);

    /// Upstream check_retry_result.
    std::string checkRetryResult(const std::string& retryResult);
    void reset() { applied_ = false; }
    StatusMap getStatus(double eventtime) const;

private:
    bool applied_ = false;
};

/**
 * @brief Upstream z_tilt.RetryHelper — RETRIES/RETRY_TOLERANCE probe
 * loop control shared by Z_TILT_ADJUST and QUAD_GANTRY_LEVEL.
 */
class RetryHelper {
public:
    RetryHelper(ConfigWrapper& config, std::string errorMsgExtra = "");

    /// Upstream start(gcmd).
    void start(GcodeCommand& gcmd);
    /// Upstream check_increase.
    bool checkIncrease(double error);
    /// Upstream check_retry(z_positions) -> "done" | "retry".
    /// Throws CommandError on abort conditions.
    std::string checkRetry(const std::vector<double>& zPositions);

private:
    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    int defaultMaxRetries_ = 0;
    double defaultRetryTolerance_ = 0.;
    std::string errorMsgExtra_;
    std::string valueLabel_ = "Probed points range";

    int maxRetries_ = 0;
    double retryTolerance_ = 0.;
    int currentRetry_ = 0;
    std::optional<double> previous_;
    int increasing_ = 0;
};

// ---------------------------------------------------------------------------
// bed_tilt.py
// ---------------------------------------------------------------------------

class BedTiltCalibrate;

/// Upstream bed_tilt.BedTilt — gcode_move transform applying the
/// x_adjust/y_adjust/z_adjust plane to Z.
class BedTilt : public PrinterObject, public MoveTransform {
public:
    explicit BedTilt(ConfigWrapper& config);

    // -- MoveTransform ---------------------------------------------------
    void move(const Coord& newPos, double speed) override;
    Coord getPosition() const override;

    /// Upstream update_adjust — also writes autosave config.
    void updateAdjust(double xAdjust, double yAdjust, double zAdjust);

    double xAdjust() const { return xAdjust_; }
    double yAdjust() const { return yAdjust_; }
    double zAdjust() const { return zAdjust_; }

private:
    void handleConnect();
    ToolHead* toolhead() const;

    Printer* printer_ = nullptr;
    GCodeMove* gcodeMove_ = nullptr;
    mutable ToolHead* toolhead_ = nullptr;
    double xAdjust_ = 0., yAdjust_ = 0., zAdjust_ = 0.;
    std::unique_ptr<BedTiltCalibrate> calibrate_;
};

/// Upstream bed_tilt.BedTiltCalibrate — BED_TILT_CALIBRATE command.
class BedTiltCalibrate {
public:
    BedTiltCalibrate(ConfigWrapper& config, BedTilt& bedTilt);

private:
    /// ProbePointsHelper finalize callback (upstream probe_finalize).
    std::string probeFinalize(const std::vector<ProbeResult>& positions);
    void cmdBedTiltCalibrate(GcodeCommand& gcmd);
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    BedTilt* bedTilt_ = nullptr;
    std::unique_ptr<ProbePointsHelper> probeHelper_;
    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// bed_screws.py
// ---------------------------------------------------------------------------

/// Upstream bed_screws.BedScrews — BED_SCREWS_ADJUST + dynamic
/// ACCEPT/ADJUSTED/ABORT walkthrough commands.
class BedScrews : public PrinterObject {
public:
    explicit BedScrews(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    struct Screw {
        std::array<double, 2> coord{};
        std::string name;
    };

    void reset();
    void move(const std::array<std::optional<double>, 3>& coord,
              double speed);
    void moveToScrew(const std::string& state, size_t screw);
    void unregisterCommands();

    void cmdBedScrewsAdjust(GcodeCommand& gcmd);
    void cmdAccept(GcodeCommand& gcmd);
    void cmdAdjusted(GcodeCommand& gcmd);
    void cmdAbort(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;

    std::vector<Screw> adjust_;
    std::vector<Screw> fine_;
    size_t numberOfScrews_ = 0;
    double speed_ = 50.;
    double liftSpeed_ = 5.;
    double horizontalMoveZ_ = 5.;
    double probeZ_ = 0.;

    std::optional<std::string> state_;
    size_t currentScrew_ = 0;
    int acceptedScrews_ = 0;
};

// ---------------------------------------------------------------------------
// screws_tilt_adjust.py
// ---------------------------------------------------------------------------

/// Upstream screws_tilt_adjust.ScrewsTiltAdjust — SCREWS_TILT_CALCULATE.
class ScrewsTiltAdjust : public PrinterObject {
public:
    explicit ScrewsTiltAdjust(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    struct Screw {
        std::array<double, 2> coord{};
        std::string name;
    };
    struct ScrewResult {
        double z = 0.;
        std::string sign;
        std::string adjust;
        bool isBase = false;
    };

    void cmdScrewsTiltCalculate(GcodeCommand& gcmd);
    std::string probeFinalize(const std::vector<ProbeResult>& positions);
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::vector<Screw> screws_;
    int thread_ = 0;
    std::optional<std::string> direction_;
    std::optional<double> maxDiff_;
    bool maxDiffError_ = false;
    std::map<std::string, ScrewResult> results_;
    std::unique_ptr<ProbePointsHelper> probeHelper_;
    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// z_tilt.py
// ---------------------------------------------------------------------------

/// Upstream z_tilt.ZTilt — Z_TILT_ADJUST.
class ZTilt : public PrinterObject {
public:
    explicit ZTilt(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdZTiltAdjust(GcodeCommand& gcmd);
    std::string probeFinalize(const std::vector<ProbeResult>& positions);
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::vector<std::array<double, 2>> zPositions_;
    RetryHelper retryHelper_;
    std::unique_ptr<ProbePointsHelper> probeHelper_;
    ZAdjustStatus zStatus_;
    std::unique_ptr<ZAdjustHelper> zHelper_;
    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// quad_gantry_level.py
// ---------------------------------------------------------------------------

/// Upstream quad_gantry_level.QuadGantryLevel — QUAD_GANTRY_LEVEL.
class QuadGantryLevel : public PrinterObject {
public:
    explicit QuadGantryLevel(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void cmdQuadGantryLevel(GcodeCommand& gcmd);
    std::string probeFinalize(const std::vector<ProbeResult>& positions);
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    /// Upstream linefit/plot helpers.
    static std::pair<double, double> linefit(const std::array<double, 2>& p1,
                                             const std::array<double, 2>& p2);
    static double plot(const std::pair<double, double>& f, double x);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    RetryHelper retryHelper_;
    double maxAdjust_ = 4.;
    double horizontalMoveZ_ = 5.;
    std::unique_ptr<ProbePointsHelper> probeHelper_;
    ZAdjustStatus zStatus_;
    std::unique_ptr<ZAdjustHelper> zHelper_;
    std::vector<std::array<double, 2>> gantryCorners_;
    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// skew_correction.py
// ---------------------------------------------------------------------------

/// Upstream calc_skew_factor(ac, bd, ad).
double calcSkewFactor(double ac, double bd, double ad);

/// Upstream skew_correction.PrinterSkew — gcode_move transform plus
/// GET_CURRENT_SKEW / CALC_MEASURED_SKEW / SET_SKEW / SKEW_PROFILE.
class PrinterSkew : public PrinterObject, public MoveTransform {
public:
    explicit PrinterSkew(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- MoveTransform ---------------------------------------------------
    void move(const Coord& newPos, double speed) override;
    Coord getPosition() const override;

private:
    void handleConnect();
    void loadStorage(ConfigWrapper& config);
    Coord calcSkew(const Coord& pos) const;
    Coord calcUnskew(const Coord& pos) const;
    void updateSkew(double xyFactor, double xzFactor, double yzFactor);

    void cmdGetCurrentSkew(GcodeCommand& gcmd);
    void cmdCalcMeasuredSkew(GcodeCommand& gcmd);
    void cmdSetSkew(GcodeCommand& gcmd);
    void cmdSkewProfile(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::string name_;
    std::string currentProfileName_;
    MoveTransform* nextTransform_ = nullptr;
    double xyFactor_ = 0., xzFactor_ = 0., yzFactor_ = 0.;
    /// Upstream skew_profiles: name -> {xy_skew, xz_skew, yz_skew}.
    std::map<std::string, std::array<double, 3>> skewProfiles_;
};

/// Upstream load_config for all six modules (KLIPPY-043).
void registerBedLevelingModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
