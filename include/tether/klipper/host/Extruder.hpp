#pragma once

/**
 * @file Extruder.hpp
 * @brief KLIPPY-033 — host port of klippy/kinematics/extruder.py:
 *        PrinterExtruder (the toolhead extra-axis "E" implementation
 *        with kinematic checks, pressure-advance trapq feed, and
 *        ACTIVATE_EXTRUDER / M104 / M109 commands) and ExtruderStepper
 *        (dedicated E stepper with SET_PRESSURE_ADVANCE /
 *        SET_EXTRUDER_ROTATION_DISTANCE / SYNC_EXTRUDER_MOTION mux
 *        commands).
 */

#include <memory>
#include <string>

#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/ExtruderStepperKinematics.hpp"
#if TETHER_ENABLE_PRESSURE_ADVANCE
#include "tether/klipper/motion/MotionTranslator.hpp"
#endif
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class PrinterHeaters;
class MotionQueuing;

/// Upstream kinematics.extruder.ExtruderStepper — an MCUStepper bound
/// to the E-axis kinematics (kin_extruder.c) plus pressure-advance
/// parameters and motion-queue sync.
class ExtruderStepper {
public:
    explicit ExtruderStepper(ConfigWrapper& config);
    ~ExtruderStepper();
    ExtruderStepper(const ExtruderStepper&) = delete;
    ExtruderStepper& operator=(const ExtruderStepper&) = delete;

    const std::string& name() const { return name_; }
    MCUStepper* stepper() const { return stepper_.get(); }

    /// Upstream get_status(eventtime).
    StatusMap getStatus(double eventtime);
    /// Upstream find_past_position(print_time).
    double findPastPosition(double printTime);
    /// Upstream sync_to_extruder(extruder_name).
    void syncToExtruder(const std::string& extruderName);
    /// Upstream _set_pressure_advance. Updates the linear coefficient
    /// and smoothing fields while preserving the configured compensation
    /// model (MODEL selects whether they are active).
    void setPressureAdvance(double pressureAdvance, double smoothTime);
#if TETHER_ENABLE_PRESSURE_ADVANCE
    /// Install the full Tether extrusion-compensation configuration.
    /// Non-linear models require motion_executor=tether because the
    /// upstream-compatible trapq kinematics can only apply linear PA.
    void setPressureAdvanceConfig(
        const motion::PressureAdvanceConfig& config);
    /// Live extrusion-compensation configuration.
    const motion::PressureAdvanceConfig& pressureAdvanceConfig() const
    {
        return paConfig_;
    }
#endif
    void cmdSetPressureAdvance(GcodeCommand& gcmd);
    void cmdDefaultSetPressureAdvance(GcodeCommand& gcmd);
    void cmdSetERotationDistance(GcodeCommand& gcmd);
    void cmdSyncExtruderMotion(GcodeCommand& gcmd);

    // Test/inspection.
    double pressureAdvance() const { return pressureAdvance_; }
    double smoothTime() const { return pressureAdvanceSmoothTime_; }
    const std::string& motionQueue() const { return motionQueue_; }
    bool hasMotionQueue() const { return hasMotionQueue_; }

    /// Upstream _handle_connect (klippy:connect event callback).
    /// Public so tests can apply configured PA without running the full
    /// klippy:connect chain (which includes the MCU config handshake).
    void handleConnect();

    Printer* printer_;
    std::string name_;
    double pressureAdvance_ = 0.;
    double pressureAdvanceSmoothTime_ = 0.;
    double configPa_ = 0.;
    double configSmoothTime_ = 0.040;
#if TETHER_ENABLE_PRESSURE_ADVANCE
    motion::PressureAdvanceConfig paConfig_{};
    motion::PressureAdvanceConfig configPaConfig_{};
#endif
    std::shared_ptr<MCUStepper> stepper_;
    motion::ExtruderStepperKinematics* skExtruder_ = nullptr;
    std::string motionQueue_; // upstream None -> ""
    bool hasMotionQueue_ = false;
};

/// Upstream extras/extruder_stepper.py PrinterExtruderStepper — a
/// [extruder_stepper <name>] section wrapping kinematics ExtruderStepper:
/// syncs its dedicated stepper to an extruder's motion queue on
/// klippy:connect and forwards status/past-position queries.
class PrinterExtruderStepper : public PrinterObject {
public:
    explicit PrinterExtruderStepper(ConfigWrapper& config);
    ~PrinterExtruderStepper() override = default;

    /// Upstream get_status(eventtime) — forwards to the stepper.
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    /// Upstream find_past_position(print_time).
    double findPastPosition(double printTime);

    /// Upstream handle_connect (klippy:connect event callback).
    void handleConnect();

private:
    Printer* printer_ = nullptr;
    // Init order mirrors upstream: ExtruderStepper(config) is created
    // before config.get('extruder') is read.
    ExtruderStepper extruderStepper_;
    std::string extruderName_;
};

/// Upstream kinematics.extruder.PrinterExtruder — toolhead extra axis
/// tracking E position, heater, and kinematic checks.
class PrinterExtruder : public PrinterObject, public ExtraAxisHandler {
public:
    /// @param config       the [extruder] / [extruderN] section wrapper
    /// @param extruderNum  upstream extruder_num (for the T<n> gcode id)
    PrinterExtruder(ConfigWrapper& config, int extruderNum);
    ~PrinterExtruder() override = default;

    // -- ExtraAxisHandler ---------------------------------------------------
    std::string getName() const override { return name_; }
    /// Upstream extruder_num — the stable extra-axis slot index
    /// (#71 multi-extrusion: extruder <n> owns axis slot 3+<n>).
    int extruderIndex() const { return extruderNum_; }
    void processMove(double printTime, motion::Move& move,
                     size_t axisIndex) override;
    void checkMove(motion::Move& move, size_t axisIndex) override;
    double calcJunction(const motion::Move& prevMove,
                        const motion::Move& move,
                        size_t axisIndex) const override;
    StatusValue getAxisStatus(double eventtime) override;

    // -- PrinterObject --------------------------------------------------------
    /// Upstream get_status(eventtime).
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    /// Upstream stats(eventtime) -> heater stats.
    std::pair<bool, std::string> stats(double eventtime) override;

    // -- Upstream PrinterExtruder surface -------------------------------------
    double getLastPosition() const { return lastPosition_; }
    /// Update the tracked E position. Normally written by processMove;
    /// the TetherKernel motion backend bypasses processMove and calls
    /// this from ToolHead::move instead.
    void setLastPosition(double pos) { lastPosition_ = pos; }
    /// Configured extrusion-only velocity/accel limits (upstream
    /// max_extrude_only_velocity/accel) — used as hardware E limits by
    /// the TetherKernel backend.
    double maxExtrudeOnlyVelocity() const { return maxEVelocity_; }
    double maxExtrudeOnlyAccel() const { return maxEAccel_; }
    Heater* getHeater() const { return heater_; }
    motion::TrapQ* getTrapq() const { return trapq_; }
    std::string getAxisGcodeId() const override { return "E"; }
    /// Upstream find_past_position.
    double findPastPosition(double printTime);
    ExtruderStepper* extruderStepper() const { return extruderStepper_.get(); }

private:
    PrinterExtruder* selectExtruder(GcodeCommand& gcmd, double temp);
    void cmdM104(GcodeCommand& gcmd);
    Task<void> cmdM109(GcodeCommand& gcmd);
    void cmdActivateExtruder(GcodeCommand& gcmd);

    Printer* printer_;
    std::string name_;
    int extruderNum_ = 0;
    double lastPosition_ = 0.;
    PrinterHeaters* pheaters_ = nullptr;
    Heater* heater_ = nullptr;
    double nozzleDiameter_ = 0.;
    double filamentArea_ = 0.;
    double maxExtrudeRatio_ = 0.;
    double maxEVelocity_ = 0., maxEAccel_ = 0., maxEDist_ = 0.;
    double instantCornerV_ = 0.;
    motion::MotionQueuing* motionQueuing_ = nullptr;
    motion::TrapQ* trapq_ = nullptr;
    std::unique_ptr<ExtruderStepper> extruderStepper_;
};

/// Upstream kinematics.extruder.add_printer_objects: create
/// PrinterExtruder objects for [extruder], [extruder1], ... sections.
void addPrinterObjectsExtruder(ConfigWrapper& config);

} // namespace tether::klipper::host
