// KLIPPY-048 — host port of klippy/extras/manual_stepper.py
//
// Copyright (C) 2025 Tether contributors
// Upstream: Klipper ce7002bedf37e938bb483572949f3703ac6476cb
// (C) 2019-2025 Kevin O'Connor <kevin@koconnor.net>, GNU GPLv3

#include "tether/klipper/host/ManualStepper.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {
namespace {

ToolHead* lookupToolHead(Printer* printer)
{
    // Upstream lookup_object raises config_error when absent and an
    // AttributeError on a wrong-typed object — both are internal
    // errors, so ConfigError (non-CommandError) is the parity class.
    auto* th = dynamic_cast<ToolHead*>(
        printer->lookupObject("toolhead").get());
    if (!th)
        throw ConfigError("toolhead object has unexpected type");
    return th;
}

GcodeDispatch* lookupGcode(Printer* printer)
{
    return dynamic_cast<GcodeDispatch*>(
        printer->lookupObject("gcode", nullptr).get());
}

} // namespace

// ---------------------------------------------------------------------------
// ManualStepper
// ---------------------------------------------------------------------------

ManualStepper::ManualStepper(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , name_(config.getName())
{
    // Upstream: stepper_name = self.name.split()[1] — the second
    // whitespace-delimited token (Python split() treats any run of
    // whitespace as one separator and ignores leading whitespace).
    const auto isWs = [](char c) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r'
               || c == '\v' || c == '\f';
    };
    size_t pos = 0;
    while (pos < name_.size() && !isWs(name_[pos]))
        ++pos; // skip token 0
    while (pos < name_.size() && isWs(name_[pos]))
        ++pos; // skip separator run
    const size_t start = pos;
    while (pos < name_.size() && !isWs(name_[pos]))
        ++pos;
    if (start == pos)
        throw ConfigError("manual_stepper section requires a name");
    const std::string stepperName = name_.substr(start, pos - start);

    // Upstream: endstop_pin -> LookupRail (homing capable), else a bare
    // PrinterStepper (single MCUStepper).
    if (config.getOr("endstop_pin", std::nullopt).has_value()) {
        canHome_ = true;
        rail_ = LookupRail(config, /*needPositionMinmax=*/false,
                           /*defaultPositionEndstop=*/0.);
        steppers_ = rail_->getSteppers();
        railName_ = rail_->getName();
    } else {
        canHome_ = false;
        singleStepper_ = PrinterStepper(config);
        steppers_ = {singleStepper_.get()};
        railName_ = singleStepper_->getName();
    }

    velocity_ = config.getFloatOr("velocity", 5., std::nullopt,
                                 std::nullopt, 0.).value_or(5.);
    accel_ = homingAccel_ =
        config.getFloatOr("accel", 0., 0.).value_or(0.);
    nextCmdTime_ = 0.;
    commandedPos_ = 0.;
    posMin_ = config.getFloatOr("position_min", std::nullopt);
    posMax_ = config.getFloatOr("position_max", std::nullopt);

    // Setup iterative solver
    auto mq = printer_->loadObject(config, "motion_queuing");
    motionQueuing_ =
        dynamic_cast<motion::MotionQueuing*>(mq.get());
    if (!motionQueuing_)
        throw ConfigError("motion_queuing object has unexpected type");
    trapq_ = motionQueuing_->allocateTrapq();
    if (rail_) {
        rail_->setupItersolveCartesian('x');
        rail_->setTrapq(trapq_);
    } else {
        singleStepper_->setupItersolveCartesian('x');
        singleStepper_->setTrapq(trapq_);
    }

    // Extra-axis state (upstream attributes)
    axisGcodeId_.clear();
    instantCornerV_ = 0.;
    gaxisLimitVelocity_ = gaxisLimitAccel_ = 0.;

    // Register command — async so STOP_ON_ENDSTOP homing moves block
    // the g-code stream exactly like upstream's synchronous
    // do_homing_move (manual_home -> drip_move -> drip_update_time).
    auto* gcode = lookupGcode(printer_);
    if (!gcode)
        throw ConfigError("gcode object not available");
    gcode->registerAsyncMuxCommand(
        "MANUAL_STEPPER", "STEPPER", stepperName,
        [this](GcodeCommand& g) { return cmdManualStepper(g); },
        "Command a manually configured stepper");
}

// -- Toolhead-like surface (IHomingMoveTarget) -------------------------------

HomingKinematicsView ManualStepper::getHomingKinematics()
{
    HomingKinematicsView view;
    view.steppers = steppers_;
    view.calcPosition = [this](const StepperPositions& spos) {
        return calcPosition(spos);
    };
    return view;
}

double ManualStepper::getLastMoveTime()
{
    syncPrintTime();
    return nextCmdTime_;
}

void ManualStepper::flushStepGeneration()
{
    lookupToolHead(printer_)->flushStepGeneration();
}

Task<void> ManualStepper::flushStepGenerationTask()
{
    co_await lookupToolHead(printer_)->flushStepGenerationTask();
    co_return;
}

Task<void> ManualStepper::dripMove(
    const Coord& newPos, double speed, motion::DripCompletion& completion)
{
    // Upstream drip_move: submit move to own trapq, drip-update the
    // movequeue, then clear the trapq of remaining movement.
    syncPrintTime();
    const double startTime = nextCmdTime_;
    const double endTime =
        submitMove(startTime, newPos.empty() ? 0. : newPos[0], speed,
                   homingAccel_);
    co_await motionQueuing_->dripUpdateTime(startTime, endTime, completion);
    motionQueuing_->wipeTrapq(trapq_);
    co_return;
}

void ManualStepper::setPosition(const Coord& newPos,
                                const std::string& /*homingAxes*/)
{
    doSetPosition(newPos.empty() ? 0. : newPos[0]);
}

Coord ManualStepper::calcPosition(
    const StepperPositions& stepperPositions) const
{
    // Upstream: [stepper_positions[self.rail.get_name()], 0., 0.] —
    // a missing key is a KeyError (internal error) upstream.
    auto it = stepperPositions.find(railName_);
    if (it == stepperPositions.end())
        throw ConfigError("Unable to determine manual stepper position");
    return {it->second, 0., 0.};
}

// -- ExtraAxisHandler ---------------------------------------------------------

void ManualStepper::processMove(double printTime, motion::Move& move,
                                size_t axisIndex)
{
    const double axisR = move.axesR.at(axisIndex);
    const double startPos = move.startPos.at(axisIndex);
    const double accel = move.accel * axisR;
    const double startV = move.startV * axisR;
    const double cruiseV = move.cruiseV * axisR;
    trapq_->append(printTime, move.accelT, move.cruiseT, move.decelT,
                   startPos, 0., 0.,
                   1., 0., 0.,
                   startV, cruiseV, accel);
    commandedPos_ = move.endPos.at(axisIndex);
}

void ManualStepper::checkMove(motion::Move& move, size_t axisIndex)
{
    // Check move is in bounds
    const double movepos = move.endPos.at(axisIndex);
    if ((posMin_.has_value() && movepos < *posMin_)
        || (posMax_.has_value() && movepos > *posMax_))
        move.moveError();
    // Check if need to limit maximum velocity and acceleration
    const double axisRatio =
        move.moveD / std::abs(move.axesD.at(axisIndex));
    double limitVelocity = gaxisLimitVelocity_ * axisRatio;
    double limitAccel = gaxisLimitAccel_ * axisRatio;
    if (!move.isKinematicMove && accel_ != 0.)
        limitAccel = std::min(limitAccel, accel_ * axisRatio);
    move.limitSpeed(limitVelocity, limitAccel);
}

double ManualStepper::calcJunction(const motion::Move& prevMove,
                                   const motion::Move& move,
                                   size_t axisIndex) const
{
    const double diffR =
        move.axesR.at(axisIndex) - prevMove.axesR.at(axisIndex);
    if (diffR != 0.)
        return std::pow(instantCornerV_ / std::abs(diffR), 2);
    return move.maxCruiseV2;
}

StatusValue ManualStepper::getAxisStatus(double /*eventtime*/)
{
    // Upstream ManualStepper has no per-axis status payload; the
    // extra_axes status map only needs the name (getName).
    return statusNull();
}

// -- Command helpers ------------------------------------------------------------

void ManualStepper::syncPrintTime()
{
    ToolHead* th = lookupToolHead(printer_);
    const double printTime = th->getLastMoveTime();
    if (nextCmdTime_ > printTime)
        th->dwell(nextCmdTime_ - printTime);
    else
        nextCmdTime_ = printTime;
}

void ManualStepper::doEnable(bool enable)
{
    std::vector<std::string> stepperNames;
    for (MCUStepper* s : steppers_)
        stepperNames.push_back(s->getName());
    // Upstream lookup_object('stepper_enable') — config_error when
    // absent (single-arg lookupObject throws ConfigError, mapped to
    // the same internal-error path by the dispatcher).
    auto se = std::dynamic_pointer_cast<PrinterStepperEnable>(
        printer_->lookupObject("stepper_enable"));
    if (!se)
        throw ConfigError("stepper_enable object has unexpected type");
    se->setMotorsEnable(stepperNames, enable);
}

void ManualStepper::doSetPosition(double setpos)
{
    lookupToolHead(printer_)->flushStepGeneration();
    commandedPos_ = setpos;
    if (rail_)
        rail_->setPosition(commandedPos_, 0., 0.);
    else
        singleStepper_->setPosition(commandedPos_, 0., 0.);
}

double ManualStepper::submitMove(double movetime, double movepos,
                                 double speed, double accel)
{
    const double cp = commandedPos_;
    const double dist = movepos - cp;
    const auto [axisR, accelT, cruiseT, cruiseV] =
        calcMoveTime(dist, speed, accel);
    trapq_->append(movetime, accelT, cruiseT, accelT,
                   cp, 0., 0., axisR, 0., 0., 0., cruiseV, accel);
    commandedPos_ = movepos;
    return movetime + accelT + cruiseT + accelT;
}

void ManualStepper::doMove(double movepos, double speed, double accel,
                           bool sync)
{
    syncPrintTime();
    nextCmdTime_ = submitMove(nextCmdTime_, movepos, speed, accel);
    motionQueuing_->noteMcuMovequeueActivity(nextCmdTime_);
    if (sync)
        syncPrintTime();
}

Task<void> ManualStepper::doHomingMove(double movepos, double speed,
                                       double accel, bool probePos,
                                       bool triggered, bool checkTriggered)
{
    if (!canHome_)
        throw CommandError("No endstop for this manual stepper");
    homingAccel_ = accel;
    const Coord pos = {movepos, 0., 0., 0.};
    // Upstream lookup_object('homing') — config_error when absent;
    // a wrong-typed object is an internal error upstream (AttributeError).
    auto* phoming = dynamic_cast<PrinterHoming*>(
        printer_->lookupObject("homing").get());
    if (!phoming)
        throw ConfigError("homing object has unexpected type");
    co_await phoming->manualHome(*this, rail_->getEndstops(), pos, speed,
                                 probePos, triggered, checkTriggered);
    syncPrintTime();
    co_return;
}

Task<void> ManualStepper::cmdManualStepper(GcodeCommand& gcmd)
{
    if (gcmd.params().find("GCODE_AXIS") != nullptr) {
        commandWithGcodeAxis(gcmd);
        co_return;
    }
    if (!axisGcodeId_.empty())
        throw CommandError("Must unregister from gcode axis first");
    // ENABLE
    if (gcmd.params().find("ENABLE") != nullptr) {
        const int64_t enable = gcmd.getInt("ENABLE");
        doEnable(enable != 0);
    }
    // SET_POSITION
    if (gcmd.params().find("SET_POSITION") != nullptr) {
        const double setpos = gcmd.getFloat("SET_POSITION");
        // Upstream set_position flushes step generation synchronously
        // before resetting the rail/stepper position; await so queued
        // moves become steps against the pre-reset position (the
        // IHomingMoveTarget::setPosition path cannot co_await and keeps
        // the deferred flushStepGeneration inside doSetPosition).
        co_await lookupToolHead(printer_)->flushStepGenerationTask();
        doSetPosition(setpos);
    }
    // SPEED / ACCEL (upstream get_float defaults: self.velocity/self.accel)
    const double speed = gcmd.getFloat("SPEED", velocity_,
                                       std::nullopt, std::nullopt, 0.);
    const double accel = gcmd.getFloat("ACCEL", accel_, 0.);

    const std::string* homingMove =
        gcmd.params().find("STOP_ON_ENDSTOP");
    if (homingMove != nullptr) {
        std::string hm = *homingMove;
        // Deprecated numeric values (upstream old_map).  Param values
        // arrive uppercased exactly as upstream; the string compares
        // below intentionally mirror upstream (no lowercasing).
        static const std::map<std::string, std::string> oldMap = {
            {"-2", "try_inverted_home"}, {"-1", "inverted_home"},
            {"1", "home"},             {"2", "try_home"}};
        auto oit = oldMap.find(hm);
        if (oit != oldMap.end()) {
            if (auto cfg = printer_->configObject())
                cfg->deprecateGcode("MANUAL_STEPPER", "STOP_ON_ENDSTOP",
                                    hm);
            hm = oit->second;
        }
        const bool isTry = hm.rfind("try_", 0) == 0;
        if (isTry)
            hm = hm.substr(4);
        const bool isInverted = hm.rfind("inverted_", 0) == 0;
        if (isInverted)
            hm = hm.substr(9);
        if (hm != "probe" && hm != "home")
            throw CommandError("Unknown STOP_ON_ENDSTOP request");
        const bool isProbe = (hm == "probe");
        const double movepos = gcmd.getFloat("MOVE");
        if ((posMin_.has_value() && movepos < *posMin_)
            || (posMax_.has_value() && movepos > *posMax_))
            throw CommandError("Move out of range");
        // Upstream do_homing_move blocks inside the g-code coroutine
        // (manual_home -> drip_move -> drip_update_time); co_awaiting
        // here gives identical stream-stalling semantics and lets
        // CommandError/non-CommandError propagate through the
        // dispatcher's standard error paths.
        co_await doHomingMove(movepos, speed, accel, isProbe, !isInverted,
                              !isTry);
    } else if (gcmd.params().find("MOVE") != nullptr) {
        const double movepos = gcmd.getFloat("MOVE");
        if ((posMin_.has_value() && movepos < *posMin_)
            || (posMax_.has_value() && movepos > *posMax_))
            throw CommandError("Move out of range");
        const int64_t sync = gcmd.getInt("SYNC", 1);
        doMove(movepos, speed, accel, sync != 0);
    } else if (gcmd.getInt("SYNC", 0) != 0) {
        syncPrintTime();
    }
    co_return;
}

void ManualStepper::commandWithGcodeAxis(GcodeCommand& gcmd)
{
    // Upstream looks up "gcode_move" first (raises if absent).
    printer_->lookupObject("gcode_move");
    ToolHead* th = lookupToolHead(printer_);
    std::string gcodeAxis = gcmd.get("GCODE_AXIS");
    for (auto& c : gcodeAxis)
        c = static_cast<char>(std::toupper(
            static_cast<unsigned char>(c)));
    const double instantCornerV = gcmd.getFloat(
        "INSTANTANEOUS_CORNER_VELOCITY", 1., 0.);
    const double limitVelocity = gcmd.getFloat(
        "LIMIT_VELOCITY", 999999.9, std::nullopt, std::nullopt, 0.);
    const double limitAccel = gcmd.getFloat(
        "LIMIT_ACCEL", 999999.9, std::nullopt, std::nullopt, 0.);
    if (!axisGcodeId_.empty()) {
        if (!gcodeAxis.empty())
            throw CommandError("Must unregister axis first");
        // Unregister
        th->removeExtraAxis(this);
        axisGcodeId_.clear();
        return;
    }
    const bool validAxis =
        gcodeAxis.size() == 1
        && std::isupper(static_cast<unsigned char>(gcodeAxis[0])) != 0
        && gcodeAxis != "X" && gcodeAxis != "Y" && gcodeAxis != "Z"
        && gcodeAxis != "E" && gcodeAxis != "F" && gcodeAxis != "N";
    if (!validAxis) {
        if (gcodeAxis.empty())
            // Request to unregister already unregistered axis
            return;
        throw CommandError("Not a valid GCODE_AXIS");
    }
    for (ExtraAxisHandler* ea : th->getExtraAxes()) {
        if (ea != nullptr && ea->getAxisGcodeId() == gcodeAxis)
            throw CommandError("Axis '" + gcodeAxis
                               + "' already registered");
    }
    axisGcodeId_ = gcodeAxis;
    instantCornerV_ = instantCornerV;
    gaxisLimitVelocity_ = limitVelocity;
    gaxisLimitAccel_ = limitAccel;
    th->addExtraAxis(this, commandedPos_);
}

} // namespace tether::klipper::host
