#pragma once

/**
 * @file Probe.hpp
 * @brief KLIPPY-036 — host port of klippy/extras/probe.py: the `[probe]`
 *        module (PrinterProbe) and its helpers — ProbeParameterHelper,
 *        ProbeOffsetsHelper, ProbeEndstopWrapper (the mcu_endstop-facing
 *        session object), DescendToEndstopHelper + LookupZSteppers,
 *        SampleAveragingHelper (the object returned by
 *        start_probe_session), ProbeCommandHelper (QUERY_PROBE/PROBE/
 *        PROBE_CALIBRATE/PROBE_ACCURACY/Z_OFFSET_APPLY_PROBE),
 *        ProbePointsHelper, HomingViaProbeHelper (the
 *        probe:z_virtual_endstop pseudo-pin), calc_probe_z_average and
 *        run_single_probe.
 *
 * Coroutine mapping: upstream blocks inside the gcode coroutine, so
 * descend_until_trigger / run_probe / query_endstop are Task<>s here.
 * Gcode handlers are synchronous in this port — command bodies that
 * need to co_await are launched as reactor Tasks (same pattern as
 * PrinterHoming::runHome) on a durable shared_ptr<GcodeCommand>.
 * home_rails co_awaits the same session methods directly.
 */

#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp" // Coord
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/McuEndstop.hpp" // IEndstop
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class Printer;
class PrinterPins;
class PrinterGCodeMacro;
class PrinterProbe;
class ToolHead;
class IEndstop;

/// Upstream HINT_TIMEOUT (appended to probe timeout errors).
inline constexpr const char* kProbeHintTimeout =
    "\nIf the probe did not move far enough to trigger, then\n"
    "consider reducing the Z axis minimum position so the probe\n"
    "can travel further (the Z minimum position can be negative).\n";

/// Upstream calc_probe_z_average — mean or median ProbeResult.
ProbeResult calcProbeZAveragingHelper(
    const std::vector<ProbeResult>& positions,
    const std::string& method = "average");

/// Upstream get_probe_params result dict.
struct ProbeParams {
    double probeSpeed = 0.;
    double liftSpeed = 0.;
    int samples = 1;
    double sampleRetractDist = 0.;
    double samplesTolerance = 0.;
    int samplesRetries = 0;
    std::string samplesResult = "average";
};

/**
 * @brief Upstream ProbeParameterHelper — speed/sample config plus the
 * per-command PROBE_SPEED/LIFT_SPEED/SAMPLES/... overrides.
 */
class ProbeParameterHelper {
public:
    explicit ProbeParameterHelper(ConfigWrapper& config);

    /**
     * Upstream get_probe_params(gcmd=None).  @p gcmd may be nullptr to
     * use the dummy command (config defaults only).  Virtual so
     * load_cell_probe's LoadCellParameterHelper can override it with
     * the upstream sample_retract_dist -> load_cell_retract_dist remap.
     */
    virtual ProbeParams getProbeParams(const GcodeCommand* gcmd = nullptr) const;

private:
    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::shared_ptr<GcodeCommand> dummyGcmd_;
    double speed_ = 5.;
    double liftSpeed_ = 5.;
    int sampleCount_ = 1;
    double sampleRetractDist_ = 2.;
    std::string samplesResult_ = "average";
    double samplesTolerance_ = 0.1;
    int samplesRetries_ = 0;
};

/// Upstream ProbeOffsetsHelper — x_offset/y_offset/z_offset.
class ProbeOffsetsHelper {
public:
    explicit ProbeOffsetsHelper(ConfigWrapper& config);
    const std::array<double, 3>& getOffsets() const { return offsets_; }

private:
    std::array<double, 3> offsets_{0., 0., 0.};
};

class ProbeEndstopWrapper;

/**
 * @brief Upstream DescendToEndstopHelper — performs the actual
 * probing_move to the configured minimum Z and records ProbeResults.
 * Also ports LookupZSteppers (z-axis stepper registration on the probe
 * endstop for trsync homing).
 */
class DescendToEndstopHelper {
public:
    DescendToEndstopHelper(ConfigWrapper& config, IEndstop* probeEndstop,
                           std::shared_ptr<PrinterObject> probeEndstopOwner,
                           ProbeOffsetsHelper& probeOffsets,
                           ProbeParameterHelper& paramHelper,
                           bool alwaysCheckMovement = false);

    /// Upstream descend_until_trigger — coroutine form.
    Task<void> descendUntilTrigger(std::shared_ptr<GcodeCommand> gcmd);
    /// Upstream pull_trigger_positions / clear_trigger_positions.
    std::vector<ProbeResult> pullTriggerPositions();
    void clearTriggerPositions() { (void)pullTriggerPositions(); }

private:
    /// Upstream LookupZSteppers._handle_mcu_identify (idempotent).
    void addZSteppers();

    Printer* printer_ = nullptr;
    IEndstop* probe_ = nullptr;
    std::shared_ptr<PrinterObject> probeOwner_;
    ProbeOffsetsHelper* probeOffsets_ = nullptr;
    ProbeParameterHelper* paramHelper_ = nullptr;
    bool alwaysCheckMovement_ = false;
    double zMinPosition_ = 0.;
    std::vector<ProbeResult> results_;
    std::vector<std::string> addedSteppers_;
};

/**
 * @brief Upstream ProbeEndstopWrapper — the object probe.py calls
 * "mcu_probe": wraps the real [probe] pin endstop, runs
 * activate/deactivate gcode around each descend, and tracks the
 * multi-probe OFF/FIRST/ON state machine.
 */
class ProbeEndstopWrapper {
public:
    ProbeEndstopWrapper(ConfigWrapper& config,
                        ProbeOffsetsHelper& probeOffsets,
                        ProbeParameterHelper& paramHelper);

    /// Upstream start_probe_session(gcmd) — returns nothing; the
    /// "session" object upstream returns is SampleAveragingHelper.
    void startProbeSession(GcodeCommand& gcmd);
    /// Upstream run_probe — coroutine form.
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd);
    /// Upstream pull_probed_results / end_probe_session.
    std::vector<ProbeResult> pullProbedResults();
    void endProbeSession();

    /// Upstream self.query_endstop — callable(print_time) -> Task<int>.
    std::function<Task<int>(double printTime)> queryEndstop() const;
    /// The underlying pin endstop (McuEndstop) for HomingViaProbeHelper.
    IEndstop* pinEndstop() const { return pinEndstop_; }

private:
    /// Rendered [probe] activate_gcode/deactivate_gcode template runner
    /// (upstream gcode_macro.load_template -> run_gcode_from_command).
    struct MacroTemplate {
        PrinterGCodeMacro* gcm = nullptr;
        GcodeDispatch* gcode = nullptr;
        std::string name;
        void runGcodeFromCommand();
    };

    enum class MultiState { kOff, kFirst, kOn };

    void raiseProbe();
    void lowerProbe();
    void probePrepare();
    void probeFinish();

    Printer* printer_ = nullptr;
    bool stowOnEachSample_ = true;
    MacroTemplate activateGcode_;
    MacroTemplate deactivateGcode_;
    std::shared_ptr<PrinterObject> pinEndstopOwner_;
    IEndstop* pinEndstop_ = nullptr;
    std::optional<DescendToEndstopHelper> homingHelper_;
    MultiState multi_ = MultiState::kOff;
};

/**
 * @brief Upstream HomingViaProbeHelper's virtual endstop — a
 * PrinterObject implementing IEndstop (and IPinChip for
 * pins.register_chip('probe', ...)) that is returned by
 * setup_pin('endstop', 'z_virtual_endstop').  get_position_endstop
 * returns the configured probe z_offset; home_start/home_wait raise
 * the upstream internal-error CommandError; query_endstop delegates
 * to the real probe pin endstop.
 */
class ProbeVirtualEndstop : public PrinterObject,
                            public IEndstop,
                            public IPinChip,
                            public std::enable_shared_from_this<ProbeVirtualEndstop> {
public:
    ProbeVirtualEndstop(Printer* printer, double positionEndstop,
                        std::function<Task<int>(double)> queryEndstopCb);

    // -- IEndstop ---------------------------------------------------------
    void addStepper(TriggerStepper* stepper) override { (void)stepper; }
    std::vector<TriggerStepper*> getSteppers() const override { return {}; }
    Completion<bool> homeStart(double, double, int, double,
                               bool = true) override;
    Task<double> homeWait(double homeEndTime) override;
    Task<int> queryEndstop(double printTime) override;
    std::optional<double> getPositionEndstop() const override {
        return positionEndstop_;
    }

    // -- IPinChip ---------------------------------------------------------
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

private:
    double positionEndstop_ = 0.;
    std::function<Task<int>(double)> queryEndstopCb_;
};

/**
 * @brief Upstream SampleAveragingHelper — the object returned by
 * PrinterProbe::start_probe_session (upstream `probe_session`).
 * Tracks hw-session state, runs the multi-sample tolerance loop, and
 * accumulates per-run_probe results for pull_probed_results.
 */
class SampleAveragingHelper {
public:
    SampleAveragingHelper(Printer& printer,
                          ProbeParameterHelper& paramHelper,
                          ProbeEndstopWrapper& hwSession);

    /// Upstream start_probe_session — returns *this like upstream.
    SampleAveragingHelper& startProbeSession(GcodeCommand& gcmd);
    /// Upstream run_probe — coroutine form.
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd);
    /// Upstream pull_probed_results / end_probe_session.
    std::vector<ProbeResult> pullProbedResults();
    void endProbeSession();

private:
    /// Upstream _probe — one tolerated sample (coroutine).
    Task<ProbeResult> probe(std::shared_ptr<GcodeCommand> gcmd);
    /// Upstream _handle_command_error / _probe_state_error.
    void handleCommandError();
    [[noreturn]] void probeStateError();

    Printer* printer_ = nullptr;
    ProbeParameterHelper* paramHelper_ = nullptr;
    ProbeEndstopWrapper* hwSession_ = nullptr;
    bool hwSessionActive_ = false;
    std::vector<ProbeResult> results_;
};

/**
 * @brief Upstream ProbePointsHelper — probe a configured point list
 * (used by bed_mesh et al.).  startProbe is a coroutine for the
 * automatic path; the manual path chains ManualProbeHelper sessions.
 */
class ProbePointsHelper {
public:
    /// Upstream finalize_callback(results) -> "retry" restarts.
    using FinalizeCallback =
        std::function<std::string(const std::vector<ProbeResult>&)>;

    ProbePointsHelper(ConfigWrapper& config, FinalizeCallback finalizeCallback,
                      std::optional<std::vector<std::array<double, 2>>>
                          defaultPoints = std::nullopt);

    void minimumPoints(size_t n);
    void updateProbePoints(
        const std::vector<std::array<double, 2>>& points, size_t minPoints);
    /// Upstream self.probe_points (read-only; quad_gantry_level
    /// validates the count is exactly 4).
    const std::vector<std::array<double, 2>>& probePoints() const
    {
        return probePoints_;
    }
    void useXYOffsets(bool useOffsets) { useOffsets_ = useOffsets; }
    double getLiftSpeed() const { return liftSpeed_; }

    /// Upstream start_probe — coroutine form (manual path runs sync
    /// inside).
    Task<void> startProbe(std::shared_ptr<GcodeCommand> gcmd);

private:
    void move(const std::vector<std::optional<double>>& coord, double speed);
    void raiseTool(bool isFirst = false);
    bool invokeCallback(const std::vector<ProbeResult>& results);
    void moveNext(size_t probeNum);
    void manualProbeStart();
    void manualProbeFinalize(const std::optional<ProbeResult>& mpresult);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    FinalizeCallback finalizeCallback_;
    std::vector<std::array<double, 2>> probePoints_;
    std::string name_;
    double defaultHorizontalMoveZ_ = 5.;
    double speed_ = 50.;
    double liftSpeed_ = 50.;
    bool useOffsets_ = false;
    std::array<double, 3> probeOffsets_{0., 0., 0.};
    std::vector<ProbeResult> manualResults_;
    double horizontalMoveZ_ = 5.;
};

/**
 * @brief Upstream ProbeCommandHelper — QUERY_PROBE / PROBE /
 * PROBE_CALIBRATE / PROBE_ACCURACY / Z_OFFSET_APPLY_PROBE plus probe
 * get_status.
 */
class ProbeCommandHelper {
public:
    ProbeCommandHelper(ConfigWrapper& config, PrinterProbe* probe,
                       std::function<Task<int>(double)> queryEndstop);

    StatusMap getStatus(double eventtime);

    // -- State surfaced through PrinterProbe -------------------------------
    std::string name_;
    int lastQuery_ = 0;
    Coord lastProbePosition_ = Coord{0., 0., 0.};
    double lastZResult_ = 0.;
    /// probe_calibrate_info = (ppos, offsets) while a calibrate is active.
    std::optional<std::pair<ProbeResult, std::array<double, 3>>>
        probeCalibrateInfo_;

private:
    /// Command bodies run as reactor Tasks on a durable gcmd; each is
    /// wrapped by runGuarded so async CommandErrors are reported like
    /// upstream gcmd.error.
    Task<void> cmdQueryProbe(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdProbe(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdProbeCalibrate(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdProbeAccuracy(std::shared_ptr<GcodeCommand> gcmd);
    Task<void> cmdZOffsetApplyProbe(std::shared_ptr<GcodeCommand> gcmd);
    void probeCalibrateFinalize(const std::optional<ProbeResult>& mpresult);
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    Printer* printer_ = nullptr;
    PrinterProbe* probe_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::function<Task<int>(double)> queryEndstop_;
    std::vector<Task<void>> pendingTasks_;
};

/// Upstream run_single_probe — coroutine form.
Task<ProbeResult> runSingleProbe(PrinterProbe& probe,
                                 std::shared_ptr<GcodeCommand> gcmd);

/**
 * @brief Upstream PrinterProbe — the 'probe' printer object loaded
 * from a [probe] config section.
 */
class PrinterProbe : public PrinterObject {
public:
    explicit PrinterProbe(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream get_probe_params / get_offsets.
    ProbeParams getProbeParams(const GcodeCommand* gcmd = nullptr) const;
    const std::array<double, 3>& getOffsets() const;

    /// Upstream start_probe_session — returns the SampleAveragingHelper
    /// (upstream `probe_session`).
    SampleAveragingHelper& startProbeSession(GcodeCommand& gcmd);

    // -- Test/inspection ----------------------------------------------------
    ProbeEndstopWrapper& mcuProbe() { return *mcuProbe_; }
    ProbeParameterHelper& paramHelper() { return paramHelper_; }
    ProbeOffsetsHelper& probeOffsets() { return probeOffsets_; }

private:
    Printer* printer_ = nullptr;
    ProbeOffsetsHelper probeOffsets_;
    ProbeParameterHelper paramHelper_;
    std::unique_ptr<ProbeEndstopWrapper> mcuProbe_;
    std::unique_ptr<SampleAveragingHelper> probeSession_;
    std::unique_ptr<ProbeCommandHelper> cmdHelper_;
    std::shared_ptr<ProbeVirtualEndstop> virtualEndstop_;
};

/// Upstream probe.load_config — registers the `probe` module
/// (Singleton; only instantiated for a [probe] section).
void registerProbeModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
