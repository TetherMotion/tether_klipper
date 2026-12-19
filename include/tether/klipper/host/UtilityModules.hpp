#pragma once

/**
 * @file UtilityModules.hpp
 * @brief Master ports of the upstream klippy/extras utility modules
 * (KLIPPY-067): save_variables, delayed_gcode, sdcard_loop,
 * tuning_tower, idle_timeout, and garbage_collection.
 *
 * Each class mirrors the upstream Python module of the same name
 * (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 * See UtilityModules.cpp for per-module port notes.
 */

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class AioExecutor;
class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class GCodeMove;
class PrinterGCodeMacro;
class ToolHead;
class VirtualSdcard;

/**
 * @brief Upstream save_variables.SaveVariables — [save_variables]
 * filename=<path>.  Persists arbitrary variables across restarts in a
 * configparser-format file ([Variables] section, ast.literal_eval
 * values).  Commands: SAVE_VARIABLE.
 */
class SaveVariables : public PrinterObject {
public:
    explicit SaveVariables(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    /// Upstream get_status: {'variables': allVariables}.
    StatusMap getStatus(double eventtime) override;

private:
    void loadVariables();
    void cmdSaveVariable(GcodeCommand& gcmd);
    void writeVariablesFile(
        const std::map<std::string, StatusValue>& vars);

    std::string filename_;
    std::map<std::string, StatusValue> allVariables_;
    std::shared_ptr<AioExecutor> executor_;
};

/**
 * @brief Upstream delayed_gcode.DelayedGcode — [delayed_gcode <name>]
 * gcode=<template> initial_duration=<sec>.  Runs the gcode template on
 * a reactor timer; UPDATE_DELAYED_GCODE ID=<name> DURATION=<sec>
 * reschedules it (DURATION=0 disables, nonzero inside the callback
 * requests a repeat).
 */
class DelayedGcode : public PrinterObject {
public:
    explicit DelayedGcode(ConfigWrapper& config);

private:
    void handleReady();
    double timerEvent(double eventtime);
    void cmdUpdateDelayedGcode(GcodeCommand& gcmd);

    std::string name_;
    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    std::string templateName_;
    double duration_ = 0.;
    TimerHandle timerHandler_;
    bool insideTimer_ = false;
    bool repeat_ = false;
};

/**
 * @brief Upstream sdcard_loop.SDCardLoop — [sdcard_loop].  SDCARD_LOOP_*
 * commands maintain a loop stack over the virtual_sdcard file position
 * so SD files can repeat sections.  Only meaningful while the g-code
 * being dispatched originated from the SD card (is_cmd_from_sd).
 */
class SDCardLoop : public PrinterObject {
public:
    explicit SDCardLoop(ConfigWrapper& config);

private:
    bool loopBegin(int64_t count);
    bool loopEnd();
    bool loopDesist();
    void cmdBegin(GcodeCommand& gcmd);
    void cmdEnd(GcodeCommand& gcmd);
    void cmdDesist(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    VirtualSdcard* sdcard_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    /// Upstream loop_stack: (count, file_position) pairs.
    std::vector<std::pair<int64_t, uint64_t>> loopStack_;
};

/**
 * @brief Upstream tuning_tower.TuningTower — [tuning_tower].  Installs
 * itself as the gcode_move move transform and injects a parameter
 * command (TUNING_TOWER COMMAND=.. PARAMETER=..) whenever an extrusion
 * move crosses a new Z layer.  isActive() reports upstream
 * is_active() for the exclude_object transform check.
 */
class TuningTower : public PrinterObject, public MoveTransform {
public:
    explicit TuningTower(ConfigWrapper& config);

    // -- MoveTransform ------------------------------------------------------
    void move(const Coord& newPos, double speed) override;
    Coord getPosition() const override;

    /// Upstream is_active(): a tuning test transform is installed.
    bool isActive() const { return normalTransform_ != nullptr; }

private:
    void cmdTuningTower(GcodeCommand& gcmd);
    void endTest();
    double calcValue(double z) const;
    std::string formatCommand(double value) const;

    /// Upstream CANCEL_Z_DELTA.
    static constexpr double kCancelZDelta = 2.0;

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    GCodeMove* gcodeMove_ = nullptr;

    Coord lastPosition_ = Coord(4, 0.);
    double lastZ_ = 0.;
    double start_ = 0.;
    double factor_ = 0.;
    double band_ = 0.;
    double stepDelta_ = 0.;
    double stepHeight_ = 0.;
    double skip_ = 0.;
    /// Upstream last_command_value (None -> disengaged).
    std::optional<double> lastCommandValue_;
    /// command_fmt split: prefix ends right before the %.9f conversion.
    std::string commandPrefix_;
    bool commandTraditional_ = false;
    /// Upstream normal_transform (the transform we wrapped).
    MoveTransform* normalTransform_ = nullptr;
};

/**
 * @brief Upstream idle_timeout.IdleTimeout — [idle_timeout]
 * timeout=<sec>.  Emits idle_timeout:ready / :printing / :idle events
 * and runs the configured `gcode` template (default: TURN_OFF_HEATERS
 * + M84) after the printer has been idle for `timeout` seconds.
 * Command: SET_IDLE_TIMEOUT TIMEOUT=<sec>.
 */
class IdleTimeout : public PrinterObject {
public:
    explicit IdleTimeout(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    /// Upstream get_status: state / printing_time / idle_timeout.
    StatusMap getStatus(double eventtime) override;

private:
    void handleReady();
    double timeoutHandler(double eventtime);
    double checkIdleTimeout(double eventtime);
    double transitionIdleState(double eventtime);
    void handleSyncPrintTime(const EventArgs& args);
    void cmdSetIdleTimeout(GcodeCommand& gcmd);

    /// Upstream PIN_MIN_TIME / READY_TIMEOUT.
    static constexpr double kPinMinTime = 0.100;
    static constexpr double kReadyTimeout = 0.500;

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    std::string idleGcodeTemplate_;
    double idleTimeout_ = 600.;
    TimerHandle timeoutTimer_;
    std::string state_ = "Idle";
    double lastPrintStartSystime_ = 0.;
};

/**
 * @brief Upstream garbage_collection.GarbageCollection —
 * [garbage_collection].  Upstream tunes CPython's cyclic GC (disable /
 * collect-on-idle / freeze).  There is no CPython runtime in the master
 * layer, so the module reduces to the printer object itself; the
 * upstream file has no config options, commands, or status output.
 */
class GarbageCollection : public PrinterObject {
public:
    explicit GarbageCollection(ConfigWrapper& config);
};

/**
 * @brief Register all six utility modules (KLIPPY-067).
 * save_variables/sdcard_loop/tuning_tower/idle_timeout/garbage_collection
 * are singletons; delayed_gcode is prefix-required
 * ([delayed_gcode <name>]).
 */
void registerUtilityModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
