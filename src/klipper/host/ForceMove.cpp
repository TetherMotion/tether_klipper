/**
 * @file ForceMove.cpp
 * @brief KLIPPY-031 — klippy/extras/force_move.py port.
 */

#include "tether/klipper/host/ForceMove.hpp"

#include <cctype>
#include <cmath>
#include <format>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {

ForceMove::ForceMove(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    // Setup iterative solver
    auto mq = printer_->loadObject(config, "motion_queuing");
    motionQueuing_ =
        dynamic_cast<motion::MotionQueuing*>(mq.get());
    if (!motionQueuing_)
        throw ConfigError("motion_queuing object has unexpected type");
    trapq_ = motionQueuing_->allocateTrapq();
    stepperKinematics_ = motion::cartesianStepperAlloc('x');
    // Register commands
    enableForceMove_ =
        config.getBoolOr("enable_force_move", false, true).value_or(false);
    if (enableForceMove_) {
        auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
            printer_->lookupObject("gcode", nullptr));
        if (gcode)
            gcode->registerCommand(
                "SET_KINEMATIC_POSITION",
                [this](GcodeCommand& g) { cmdSetKinematicPosition(g); },
                false, "Force a low-level kinematic position");
    }
}

ForceMove::~ForceMove()
{
    // Upstream has no destructor trapq wipe — the trapq is owned by
    // motion_queuing (which may already be destroyed at printer teardown).
    if (stepperKinematics_)
        motion::cartesianStepperFree(stepperKinematics_);
}

void ForceMove::registerStepper(ConfigWrapper& /*config*/,
                                MCUStepper* stepper)
{
    const std::string name = stepper->getName();
    steppers_[name] = stepper;
    // Reuse mux helper args checks
    auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
        printer_->lookupObject("gcode", nullptr));
    if (!gcode)
        return;
    gcode->registerMuxCommand(
        "STEPPER_BUZZ", "STEPPER", name,
        [this](GcodeCommand& g) { cmdStepperBuzz(g); },
        "Oscillate a given stepper to help id it");
    if (enableForceMove_)
        gcode->registerMuxCommand(
            "FORCE_MOVE", "STEPPER", name,
            [this](GcodeCommand& g) { cmdForceMove(g); },
            "Manually move a stepper; invalidates kinematics");
}

MCUStepper* ForceMove::lookupStepper(const std::string& name) const
{
    auto it = steppers_.find(name);
    if (it == steppers_.end())
        throw ConfigError("Unknown stepper " + name);
    return it->second;
}

bool ForceMove::forceEnable(MCUStepper* stepper)
{
    auto se = std::dynamic_pointer_cast<PrinterStepperEnable>(
        printer_->lookupObject("stepper_enable", nullptr));
    if (!se)
        return false;
    return se->setMotorsEnable({stepper->getName()}, true);
}

void ForceMove::restoreEnable(MCUStepper* stepper, bool didEnable)
{
    if (!didEnable)
        return;
    auto se = std::dynamic_pointer_cast<PrinterStepperEnable>(
        printer_->lookupObject("stepper_enable", nullptr));
    if (se)
        se->setMotorsEnable({stepper->getName()}, false);
}

std::tuple<double, double, double, double> calcMoveTime(
    double dist, double speed, double accel)
{
    double axisR = 1.;
    if (dist < 0.) {
        axisR = -1.;
        dist = -dist;
    }
    if (accel == 0. || dist == 0.)
        return {axisR, 0., dist / speed, speed};
    double maxCruiseV2 = dist * accel;
    if (maxCruiseV2 < speed * speed)
        speed = std::sqrt(maxCruiseV2);
    const double accelT = speed / accel;
    const double accelDecelD = accelT * speed;
    // accelDecelD can exceed dist by an ulp when the triangular profile
    // exactly fills the move — clamp the (mathematically non-negative)
    // cruise time.
    const double cruiseT =
        std::max(0., (dist - accelDecelD) / speed);
    return {axisR, accelT, cruiseT, speed};
}

void ForceMove::manualMove(MCUStepper* stepper, double dist, double speed,
                           double accel)
{
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead", nullptr).get());
    if (!th)
        throw CommandError("toolhead not available");
    th->flushStepGeneration();
    auto prevSk = stepper->setStepperKinematics(stepperKinematics_,
                                               nullptr);
    auto prevTrapq = stepper->setTrapq(trapq_);
    stepper->setPosition(0., 0., 0.);
    const auto [axisR, accelT, cruiseT, cruiseV] =
        tether::klipper::host::calcMoveTime(dist, speed, accel);
    double printTime = th->getLastMoveTime();
    trapq_->append(printTime, accelT, cruiseT, accelT, 0., 0., 0.,
                   axisR, 0., 0., 0., cruiseV, accel);
    printTime = printTime + accelT + cruiseT + accelT;
    motionQueuing_->noteMcuMovequeueActivity(printTime);
    th->dwell(accelT + cruiseT + accelT);
    th->flushStepGeneration();
    stepper->setTrapq(prevTrapq);
    stepper->setStepperKinematics(prevSk.sk, prevSk.freeFn);
    motionQueuing_->wipeTrapq(trapq_);
}

void ForceMove::cmdStepperBuzz(GcodeCommand& gcmd)
{
    MCUStepper* stepper = lookupStepper(gcmd.get("STEPPER"));
    printer_->log("Stepper buzz " + stepper->getName());
    const bool didEnable = forceEnable(stepper);
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead", nullptr).get());
    if (!th)
        throw CommandError("toolhead not available");
    double dist = kBuzzDistance, speed = kBuzzVelocity;
    if (stepper->unitsInRadians()) {
        dist = kBuzzRadiansDistance;
        speed = kBuzzRadiansVelocity;
    }
    for (int i = 0; i < 10; ++i) {
        manualMove(stepper, dist, speed);
        th->dwell(.050);
        manualMove(stepper, -dist, speed);
        th->dwell(.450);
    }
    restoreEnable(stepper, didEnable);
}

void ForceMove::cmdForceMove(GcodeCommand& gcmd)
{
    MCUStepper* stepper = lookupStepper(gcmd.get("STEPPER"));
    const double distance = gcmd.getFloat("DISTANCE");
    // Upstream get_float('VELOCITY', above=0.) — required.
    const double speed = gcmd.getFloat("VELOCITY");
    if (!(speed > 0.))
        throw CommandError("Invalid velocity");
    const double accel = gcmd.getFloat("ACCEL", 0., 0., std::nullopt,
                                       std::nullopt, std::nullopt);
    printer_->log(std::format("FORCE_MOVE {} distance={:.3f} "
                              "velocity={:.3f} accel={:.3f}",
                              stepper->getName(), distance, speed, accel));
    forceEnable(stepper);
    manualMove(stepper, distance, speed, accel);
}

void ForceMove::cmdSetKinematicPosition(GcodeCommand& gcmd)
{
    auto th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead", nullptr).get());
    if (!th)
        throw CommandError("toolhead not available");
    th->getLastMoveTime();
    const Coord curpos = th->getPosition();
    const double x = gcmd.getFloat("X", curpos.size() > 0 ? curpos[0] : 0.);
    const double y = gcmd.getFloat("Y", curpos.size() > 1 ? curpos[1] : 0.);
    const double z = gcmd.getFloat("Z", curpos.size() > 2 ? curpos[2] : 0.);
    std::string setHomed = gcmd.get("SET_HOMED", "xyz");
    for (auto& c : setHomed)
        c = static_cast<char>(std::tolower(c));
    std::string setHomedAxes;
    for (char a : {'x', 'y', 'z'})
        if (setHomed.find(a) != std::string::npos)
            setHomedAxes += a;
    std::string clearHomed;
    if (gcmd.params().find("CLEAR_HOMED") == nullptr) {
        // "CLEAR" is an alias for "CLEAR_HOMED"
        clearHomed = gcmd.get("CLEAR", "");
    } else {
        clearHomed = gcmd.get("CLEAR_HOMED", "");
    }
    for (auto& c : clearHomed)
        c = static_cast<char>(std::tolower(c));
    std::string clearHomedAxes;
    for (char a : {'x', 'y', 'z'})
        if (clearHomed.find(a) != std::string::npos)
            clearHomedAxes += a;
    printer_->log(std::format("SET_KINEMATIC_POSITION pos={:.3f},{:.3f},{:.3f}"
                              " set_homed={} clear_homed={}",
                              x, y, z, setHomedAxes, clearHomedAxes));
    th->setPosition({x, y, z}, setHomedAxes);
    if (auto* kin = th->getKinematics())
        kin->clearHomingState(clearHomedAxes);
}

} // namespace tether::klipper::host
