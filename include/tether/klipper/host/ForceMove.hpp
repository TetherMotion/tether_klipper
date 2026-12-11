#ifndef TETHER_KLIPPER_HOST_FORCE_MOVE_HPP
#define TETHER_KLIPPER_HOST_FORCE_MOVE_HPP

// force_move — port of upstream klippy/extras/force_move.py
// (pinned Klipper commit).  Diagnostic stepper moves that bypass
// kinematics; requires a toolhead at command time.

#include <map>
#include <memory>
#include <string>

#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/PrinterStepper.hpp" // StepperRegistrar
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {
class MotionQueuing;
}

namespace tether::klipper::host {

class GcodeCommand;

/// Upstream BUZZ_* constants.
inline constexpr double kBuzzDistance = 1.;
inline constexpr double kBuzzVelocity = kBuzzDistance / .250;
inline constexpr double kBuzzRadiansDistance = 0.017453292519943295; // M_PI/180
inline constexpr double kBuzzRadiansVelocity =
    kBuzzRadiansDistance / .250;

/// Upstream force_move.calc_move_time -> (axis_r, accel_t, cruise_t,
/// cruise_v).  Shared with manual_stepper (upstream imports it from
/// force_move).
std::tuple<double, double, double, double> calcMoveTime(
    double dist, double speed, double accel);

class ForceMove : public PrinterObject, public StepperRegistrar {
public:
    explicit ForceMove(ConfigWrapper& config);
    ~ForceMove() override;

    void registerStepper(ConfigWrapper& config,
                         MCUStepper* stepper) override;
    MCUStepper* lookupStepper(const std::string& name) const;

    /// Upstream manual_move — public: angle.py calibration and
    /// ENDSTOP_PHASE-style modules drive steppers through it.
    /// Coroutine form: upstream's flush_step_generation blocks the
    /// caller until queued steps are generated; co_await preserves
    /// that ordering before the stepper trapq/kinematics swap and
    /// restore (deferred flushing would drop or corrupt the move).
    Task<void> manualMove(MCUStepper* stepper, double dist,
                          double speed, double accel = 0.);

private:
    /// Upstream _force_enable -> did_enable.
    bool forceEnable(MCUStepper* stepper);
    /// Upstream _restore_enable.
    void restoreEnable(MCUStepper* stepper, bool didEnable);

    Task<void> cmdStepperBuzz(GcodeCommand& gcmd);
    Task<void> cmdForceMove(GcodeCommand& gcmd);
    void cmdSetKinematicPosition(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    motion::MotionQueuing* motionQueuing_ = nullptr;
    motion::TrapQ* trapq_ = nullptr;
    motion::StepperKinematics* stepperKinematics_ = nullptr;
    bool enableForceMove_ = false;
    std::map<std::string, MCUStepper*> steppers_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_FORCE_MOVE_HPP
