#pragma once

/**
 * @file TmcDriver.hpp
 * @brief Shared TMC stepper-driver machinery, porting the driver-agnostic
 * parts of upstream klippy/extras/tmc.py (pinned Klipper commit ce7002b):
 *
 * - TmcCurrentHelper + per-driver current helpers (tmc2130.py
 *   TMCCurrentHelper, tmc2240.py TMC2240CurrentHelper, tmc5160.py
 *   TMC5160CurrentHelper, tmc2660.py TMC2660CurrentHelper).
 * - TMCErrorCheck (periodic GSTAT/DRV_STATUS/temperature monitoring).
 * - TMCStallguardDump (bulk stallguard sampling; the webhooks mux
 *   endpoint is not ported — same gap as BulkSensor.hpp documents).
 * - TMCCommandHelper (INIT_TMC/SET_TMC_FIELD/SET_TMC_CURRENT/DUMP_TMC
 *   g-code commands, stepper phase tracking, enable/disable handling).
 * - TMCVirtualPinHelper (sensorless-homing virtual endstop).
 * - Config helpers: TMCWaveTableHelper, TMCMicrostepHelper, TMCtstepHelper,
 *   TMCStealthchopHelper, TMCVcoolthrsHelper, TMCVhighHelper.
 * - TmcDriver: the PrinterObject base each driver module returns.
 */

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/TmcField.hpp"

namespace tether::klipper::host {

class GcodeCommand;
class GcodeDispatch;
class TmcFieldHelper;
class MCUStepper;
class ToolHead;
class PrinterHeaters;
class HomingMove;
class IEndstop;
class ModuleRegistry;

// ---------------------------------------------------------------------------
// Current helpers (upstream TMCCurrentHelper variants)
// ---------------------------------------------------------------------------

/// Upstream ch.get_current() tuple: (run, hold, req_hold, max_cur);
/// hold/req_hold may be disengaged (TMC2660 reports None).
struct TmcCurrentInfo {
    double run = 0.;
    std::optional<double> hold;
    std::optional<double> reqHold;
    double maxCur = 0.;
};

/// Common interface for the per-driver current helpers.
class TmcCurrentHelper {
public:
    virtual ~TmcCurrentHelper() = default;
    /// Upstream get_current().
    virtual TmcCurrentInfo getCurrent() const = 0;
    /// Upstream set_current(run_current, hold_current, print_time).
    /// `holdCurrent` disengaged models upstream None (TMC2660 ignores it).
    virtual Task<void> setCurrent(double runCurrent,
                                  std::optional<double> holdCurrent,
                                  std::optional<double> printTime) = 0;
};

/// Upstream tmc2130.TMCCurrentHelper — used by tmc2130, tmc2208, tmc2209.
class Tmc2130CurrentHelper : public TmcCurrentHelper {
public:
    Tmc2130CurrentHelper(ConfigWrapper& config, TmcDevice& mcuTmc,
                         TmcFieldHelper& fields);
    TmcCurrentInfo getCurrent() const override;
    Task<void> setCurrent(double runCurrent,
                          std::optional<double> holdCurrent,
                          std::optional<double> printTime) override;

private:
    static constexpr double kMaxCurrent = 2.000;
    int calcCurrentBits(double current, bool vsense) const;
    double calcCurrentFromBits(int cs, bool vsense) const;
    /// Returns (vsense, irun, ihold).
    std::tuple<bool, int, int> calcCurrent(double runCurrent,
                                           double holdCurrent) const;

    TmcDevice* mcuTmc_;
    TmcFieldHelper* fields_;
    double reqHoldCurrent_ = 0.;
    double senseResistor_ = 0.;
};

/// Upstream tmc2240.TMC2240CurrentHelper.
class Tmc2240CurrentHelper : public TmcCurrentHelper {
public:
    Tmc2240CurrentHelper(ConfigWrapper& config, TmcDevice& mcuTmc,
                         TmcFieldHelper& fields);
    TmcCurrentInfo getCurrent() const override;
    Task<void> setCurrent(double runCurrent,
                          std::optional<double> holdCurrent,
                          std::optional<double> printTime) override;

private:
    double getIfsRms(std::optional<int> currentRange = std::nullopt) const;
    int calcCurrentRange(double current);
    int calcGlobalscaler(double current) const;
    int calcCurrentBits(double current, int globalscaler) const;
    std::tuple<int, int, int> calcCurrent(double runCurrent,
                                          double holdCurrent) const;
    double calcCurrentFromField(const std::string& fieldName) const;

    TmcDevice* mcuTmc_;
    TmcFieldHelper* fields_;
    double rref_ = 0.;
    double reqHoldCurrent_ = 0.;
};

/// Upstream tmc5160.TMC5160CurrentHelper.
class Tmc5160CurrentHelper : public TmcCurrentHelper {
public:
    Tmc5160CurrentHelper(ConfigWrapper& config, TmcDevice& mcuTmc,
                         TmcFieldHelper& fields);
    TmcCurrentInfo getCurrent() const override;
    Task<void> setCurrent(double runCurrent,
                          std::optional<double> holdCurrent,
                          std::optional<double> printTime) override;

private:
    static constexpr double kVref = 0.325;
    static constexpr double kMaxCurrent = 10.000;
    int calcGlobalscaler(double current) const;
    int calcCurrentBits(double current, int globalscaler) const;
    std::tuple<int, int, int> calcCurrent(double runCurrent,
                                          double holdCurrent) const;
    double calcCurrentFromField(const std::string& fieldName) const;

    TmcDevice* mcuTmc_;
    TmcFieldHelper* fields_;
    double reqHoldCurrent_ = 0.;
    double senseResistor_ = 0.;
};

/// Upstream tmc2660.TMC2660CurrentHelper.
class Tmc2660CurrentHelper : public TmcCurrentHelper {
public:
    Tmc2660CurrentHelper(ConfigWrapper& config, TmcDevice& mcuTmc,
                         TmcFieldHelper& fields);
    TmcCurrentInfo getCurrent() const override;
    Task<void> setCurrent(double runCurrent,
                          std::optional<double> holdCurrent,
                          std::optional<double> printTime) override;

private:
    static constexpr double kMaxCurrent = 2.400;
    int calcCurrentBits(double current, bool vsense) const;
    double calcCurrentFromBits(int cs, bool vsense) const;
    std::pair<bool, int> calcCurrent(double runCurrent) const;
    void updateCurrent(double current, double printTime);
    Task<void> updateCurrentTask(double current, double printTime);
    void handlePrinting(double printTime);
    void handleReady(double printTime);

    Printer* printer_ = nullptr;
    TmcDevice* mcuTmc_;
    TmcFieldHelper* fields_;
    double current_ = 0.;
    double senseResistor_ = 0.;
    int idleCurrentPercentage_ = 100;
    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// TMCErrorCheck (upstream TMCErrorCheck)
// ---------------------------------------------------------------------------

class TmcErrorCheck {
public:
    TmcErrorCheck(ConfigWrapper& config, TmcDevice& mcuTmc);

    /// Upstream start_checks() -> did_reset.
    Task<bool> startChecks();
    /// Upstream stop_checks().
    void stopChecks();
    /// Upstream get_status(eventtime).
    StatusMap getStatus(double eventtime);

private:
    /// Upstream reg_info list [last_value, reg_name, mask, err_mask,
    /// cs_actual_mask].
    struct RegInfo {
        int64_t lastValue = 0;
        std::string regName;
        uint32_t mask = 0;
        uint32_t errMask = 0;
        uint32_t csActualMask = 0;
    };

    /// Upstream _query_register(reg_info, try_clear) -> cleared_flags.
    Task<int64_t> queryRegister(RegInfo& info, bool tryClear = false);
    /// Upstream _query_temperature().
    Task<void> queryTemperature();
    /// Upstream _do_periodic_check(eventtime).
    Task<void> doPeriodicCheck(double eventtime);
    /// Guarded periodic runner spawned by the check timer.
    Task<void> runPeriodic(double eventtime);
    /// Timer callback wrapper (spawns doPeriodicCheck).
    double checkEvent(double eventtime);

    Printer* printer_ = nullptr;
    std::string stepperName_;
    TmcDevice* mcuTmc_;
    TmcFieldHelper* fields_;
    bool checkTimerActive_ = false;
    TimerHandle checkTimer_;
    bool checkRunning_ = false;
    std::vector<Task<void>> pendingTasks_;

    std::optional<RegInfo> gstatRegInfo_;
    bool clearGstat_ = true;
    RegInfo drvStatusRegInfo_;
    std::string irunField_ = "irun";
    std::optional<std::string> adcTempReg_;
    std::optional<uint32_t> adcTemp_;

    // Cached status fields (upstream last_drv_status/last_drv_fields).
    std::optional<int64_t> lastDrvStatus_;
    StatusMap lastDrvFields_;
    bool lastDrvFieldsValid_ = false;
};

// ---------------------------------------------------------------------------
// TMCStallguardDump (upstream TMCStallguardDump)
// ---------------------------------------------------------------------------

class TmcStallguardDump {
public:
    TmcStallguardDump(ConfigWrapper& config, TmcDevice& mcuTmc);

    /// Upstream helper is only active when the driver supports it.
    bool active() const { return active_; }

private:
    /// Upstream _query_tmc/_dump as Tasks.
    Task<void> start();
    Task<void> stop();
    Task<void> queryTmc(double eventtime);
    /// Guarded query runner spawned by the query timer.
    Task<void> runQuery(double eventtime);
    /// Timer callback wrapper.
    double queryEvent(double eventtime);
    /// Upstream _dump(eventtime) -> {"data": samples}.
    Task<StatusMap> dumpTask(double eventtime);

    Printer* printer_ = nullptr;
    std::string stepperName_;
    TmcDevice* mcuTmc_;
    Mcu* mcu_ = nullptr;
    TmcFieldHelper* fields_ = nullptr;
    bool active_ = false;
    bool sg2Supp_ = false;
    std::optional<std::string> sg4RegName_;
    bool optimizedSpi_ = false;
    bool queryTimerActive_ = false;
    bool queryDone_ = false;
    bool queryRunning_ = false;
    TimerHandle queryTimer_;
    std::vector<Task<void>> pendingTasks_;
    std::vector<std::array<double, 3>> samples_;
    std::optional<std::string> error_;
    std::unique_ptr<BatchBulkHelper> batchBulk_;
};

// ---------------------------------------------------------------------------
// TMCVirtualPinHelper (upstream TMCVirtualPinHelper)
// ---------------------------------------------------------------------------

/// Upstream TMCVirtualPinHelper — IPinChip for 'virtual_endstop'.
class TmcVirtualPinHelper : public IPinChip {
public:
    TmcVirtualPinHelper(ConfigWrapper& config, TmcDevice& mcuTmc);

    /// Upstream setup_pin(pin_type, pin_params).
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

private:
    void setField(const std::string& fieldName, int64_t value);
    /// Upstream _send_fields as a Task.
    Task<void> sendFields();
    /// Schedules sendFields() when dirty regs exist.
    void scheduleSend();
    /// Upstream handle_homing_move_begin/end (event handlers).
    void handleHomingMoveBegin();
    void handleHomingMoveEnd();

    Printer* printer_ = nullptr;
    TmcDevice* mcuTmc_ = nullptr;
    TmcFieldHelper* fields_ = nullptr;
    std::optional<std::string> diagPin_;
    std::optional<std::string> diagPinField_;
    std::shared_ptr<PrinterObject> mcuEndstop_;
    /// IEndstop view of mcuEndstop_ for homing-move membership checks
    /// (upstream compares object identity against get_mcu_endstops()).
    IEndstop* mcuEndstopIEndstop_ = nullptr;
    /// Upstream _dirty_regs/_prev_state OrderedDicts (field/reg keyed).
    std::map<std::string, uint32_t> dirtyRegs_;
    std::map<std::string, int64_t> prevState_;
    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// TMCCommandHelper (upstream TMCCommandHelper)
// ---------------------------------------------------------------------------

/// Upstream read_translate callback: (reg_name, val) -> (reg_name, val).
using TmcReadTranslate =
    std::function<std::pair<std::string, uint32_t>(const std::string&,
                                                   uint32_t)>;

class TmcCommandHelper {
public:
    TmcCommandHelper(ConfigWrapper& config, TmcDevice& mcuTmc,
                     TmcCurrentHelper& currentHelper);

    /// Upstream setup_register_dump(read_registers, read_translate).
    void setupRegisterDump(std::vector<std::string> readRegisters,
                           TmcReadTranslate readTranslate = {});

    /// Upstream get_phase_offset() -> (mcu_phase_offset, phases).
    std::pair<std::optional<int64_t>, int> getPhaseOffset() const;
    /// Upstream get_status(eventtime).
    StatusMap getStatus(double eventtime);

private:
    // -- G-code commands ---------------------------------------------------
    void cmdInitTmc(GcodeCommand& gcmd);
    void cmdSetTmcField(GcodeCommand& gcmd);
    void cmdSetTmcCurrent(GcodeCommand& gcmd);
    void cmdDumpTmc(GcodeCommand& gcmd);
    Task<void> runDumpTmc(std::shared_ptr<GcodeCommand> gcmd);
    /// Guarded async variants of the synchronous upstream handlers.
    Task<void> guardedInit(double printTime);
    Task<void> guardedSetRegister(const std::string& regName,
                                  uint32_t val, double printTime);
    Task<void> guardedSetCurrent(double runCurrent,
                                 std::optional<double> holdCurrent,
                                 double printTime);
    Task<void> guardedSyncPos();
    Task<void> guardedConnectInit();

    // -- Stepper phase tracking ---------------------------------------------
    int getPhases() const;
    Task<int64_t> queryPhase();
    /// Core of upstream _handle_sync_mcu_pos (stepper object form).
    Task<void> syncMcuPos(MCUStepper& stepper);

    // -- Stepper enable/disable ----------------------------------------------
    Task<void> doEnable(double printTime);
    Task<void> doDisable(double printTime);
    Task<void> enableTask(double printTime, bool isEnable);
    /// Upstream _init_registers(print_time=None).
    Task<void> initRegisters(std::optional<double> printTime);

    // -- Event handlers -------------------------------------------------------
    void handleSyncMcuPosEvent(const EventArgs& args);
    void handleMcuIdentify();
    void handleConnect();
    void handleStepperEnable(double printTime, bool isEnable);

    // -- Async plumbing ---------------------------------------------------------
    void schedule(Task<void> task) { pendingTasks_.push_back(std::move(task)); }

    Printer* printer_ = nullptr;
    ConfigWrapper* config_ = nullptr;
    std::string stepperName_;
    std::string name_;
    TmcDevice* mcuTmc_ = nullptr;
    TmcCurrentHelper* currentHelper_ = nullptr;
    TmcFieldHelper* fields_ = nullptr;
    MCUStepper* stepper_ = nullptr;
    std::optional<int64_t> mcuPhaseOffset_;
    std::optional<int64_t> toff_;
    std::shared_ptr<PrinterObject> stepperEnableObj_;
    PrinterStepperEnable* stepperEnable_ = nullptr;
    ReactorMutex enableMutex_;
    GcodeDispatch* gcode_ = nullptr;
    ToolHead* toolhead_ = nullptr;

    std::unique_ptr<TmcErrorCheck> echeckHelper_;
    std::unique_ptr<TmcStallguardDump> recordHelper_;

    std::vector<std::string> readRegisters_;
    TmcReadTranslate readTranslate_;
    bool dumpRegistered_ = false;

    std::vector<Task<void>> pendingTasks_;
};

// ---------------------------------------------------------------------------
// Config helpers (upstream tmc.py bottom section)
// ---------------------------------------------------------------------------

/// Upstream TMCWaveTableHelper.
void tmcWaveTableHelper(ConfigWrapper& config, TmcDevice& mcuTmc);
/// Upstream TMCMicrostepHelper — throws ConfigError when the stepper
/// section is missing.
void tmcMicrostepHelper(ConfigWrapper& config, TmcDevice& mcuTmc);
/// Upstream TMCtstepHelper — `stepper` may be null (uses the stepper
/// config section via `config`).
int64_t tmcTstepHelper(TmcDevice& mcuTmc, double velocity,
                       MCUStepper* stepper, ConfigWrapper& config);
/// Upstream TMCStealthchopHelper.
void tmcStealthchopHelper(ConfigWrapper& config, TmcDevice& mcuTmc);
/// Upstream TMCVcoolthrsHelper.
void tmcVcoolthrsHelper(ConfigWrapper& config, TmcDevice& mcuTmc);
/// Upstream TMCVhighHelper.
void tmcVhighHelper(ConfigWrapper& config, TmcDevice& mcuTmc);

// ---------------------------------------------------------------------------
// TmcDriver — the PrinterObject returned by every tmc* module
// ---------------------------------------------------------------------------

class TmcDriver : public PrinterObject {
public:
    /**
     * @param config Section config (e.g. "[tmc2209 stepper_x]").
     * @param fields FieldHelper populated with this driver's tables.
     *        Shared ownership is required: the TmcDevice transports hold
     *        a TmcFieldHelper& to this object, so it must not be moved.
     * @param mcuTmc Transport (uart/spi/2660).
     * @param currentHelper Driver current helper (already constructed —
     *        upstream constructs it before TMCCommandHelper).
     * @param virtualPin TMCVirtualPinHelper when the driver supports
     *        sensorless homing (nullptr otherwise); owned by this object.
     * @param readRegisters ReadRegisters list for DUMP_TMC.
     * @param readTranslate Optional IOIN translation callback.
     */
    TmcDriver(ConfigWrapper& config,
              std::shared_ptr<TmcFieldHelper> fields,
              std::shared_ptr<TmcDevice> mcuTmc,
              std::unique_ptr<TmcCurrentHelper> currentHelper,
              std::shared_ptr<TmcVirtualPinHelper> virtualPin,
              std::vector<std::string> readRegisters,
              TmcReadTranslate readTranslate = {});

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    /// Upstream get_phase_offset passthrough.
    std::pair<std::optional<int64_t>, int> getPhaseOffset() const;

    /// Accessors used by driver modules/tests.
    TmcFieldHelper& fields() { return *fields_; }
    TmcDevice& mcuTmc() { return *mcuTmc_; }
    TmcCommandHelper& cmdHelper() { return *cmdHelper_; }

private:
    ConfigWrapper* config_ = nullptr;
    std::shared_ptr<TmcFieldHelper> fields_;
    std::shared_ptr<TmcDevice> mcuTmc_;
    std::unique_ptr<TmcCurrentHelper> currentHelper_;
    std::shared_ptr<TmcVirtualPinHelper> virtualPin_;
    std::unique_ptr<TmcCommandHelper> cmdHelper_;
};

// ---------------------------------------------------------------------------
// Driver modules (klippy/extras/tmc*.py load_config_prefix ports)
// ---------------------------------------------------------------------------

/// Upstream tmc2130.FieldFormatters — base formatter map that every
/// other TMC driver's FieldFormatters dict() copies and updates.
std::map<std::string, TmcFieldHelper::Formatter> tmc2130FieldFormatters();

void registerTmc2130Module(ModuleRegistry& registry);
void registerTmc2208Module(ModuleRegistry& registry);
void registerTmc2209Module(ModuleRegistry& registry);
void registerTmc2240Module(ModuleRegistry& registry);
void registerTmc2660Module(ModuleRegistry& registry);
void registerTmc5160Module(ModuleRegistry& registry);
/// ad5206 / dac084S085 / mcp4018 / mcp4451 / mcp4728 current DACs.
void registerTmcCurrentDacModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
