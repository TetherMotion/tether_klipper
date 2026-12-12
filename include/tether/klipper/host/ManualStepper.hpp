#ifndef TETHER_KLIPPER_HOST_MANUAL_STEPPER_HPP
#define TETHER_KLIPPER_HOST_MANUAL_STEPPER_HPP

// manual_stepper — port of upstream klippy/extras/manual_stepper.py
// (pinned Klipper commit).  A [manual_stepper <name>] section provides
// direct stepper control via the MANUAL_STEPPER gcode command, optional
// endstop homing (STOP_ON_ENDSTOP), and optional registration as a
// toolhead extra axis (GCODE_AXIS).

#include <algorithm>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/HomingMoveTarget.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/MotionReport.hpp" // TrapqProvider
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::host {

class GcodeCommand;
class PrinterHoming;

/**
 * @brief Upstream ManualStepper — also the toolhead "extra axis" and
 *        homing driver (upstream passes `self` to manual_home and
 *        toolhead.add_extra_axis).
 */
class ManualStepper : public PrinterObject, public ExtraAxisHandler,
                       public IHomingMoveTarget, public TrapqProvider {
public:
    explicit ManualStepper(ConfigWrapper& config);
    ~ManualStepper() override = default;

    /// Upstream get_name -> config section name ("manual_stepper <name>").
    const std::string& name() const { return name_; }
    std::string getName() const override { return name_; }

    // -- IHomingMoveTarget (upstream toolhead-like surface for
    //    homing.manual_home) --------------------------------------------
    Coord getPosition() const override
    {
        return {commandedPos_, 0., 0., 0.};
    }
    HomingKinematicsView getHomingKinematics() override;
    double getLastMoveTime() override;
    void flushStepGeneration() override;
    Task<void> flushStepGenerationTask() override;
    void dwell(double delay) override { nextCmdTime_ += std::max(0., delay); }
    Task<void> dripMove(const Coord& newPos, double speed,
                        motion::DripCompletion& completion) override;
    void setPosition(const Coord& newPos,
                     const std::string& homingAxes = "") override;

    // -- ExtraAxisHandler (upstream toolhead extra_axes entry) -----------
    void processMove(double printTime, motion::Move& move,
                     size_t axisIndex) override;
    void checkMove(motion::Move& move, size_t axisIndex) override;
    double calcJunction(const motion::Move& prevMove,
                        const motion::Move& move,
                        size_t axisIndex) const override;
    StatusValue getAxisStatus(double eventtime) override;
    std::string getAxisGcodeId() const override { return axisGcodeId_; }
    /// Upstream get_trapq — consumed by motion_report dump registration.
    motion::TrapQ* getTrapq() override { return trapq_; }

    // -- Test/inspection ---------------------------------------------------
    double commandedPos() const { return commandedPos_; }
    double nextCmdTime() const { return nextCmdTime_; }
    bool canHome() const { return canHome_; }
    const std::string& axisGcodeId() const { return axisGcodeId_; }

private:
    // -- Upstream command helpers -----------------------------------------
    void syncPrintTime();
    void doEnable(bool enable);
    void doSetPosition(double setpos);
    /// Upstream _submit_move -> new next_cmd_time.
    double submitMove(double movetime, double movepos, double speed,
                      double accel);
    void doMove(double movepos, double speed, double accel, bool sync);
    /// Upstream do_homing_move — coroutine (manual_home is async).
    Task<void> doHomingMove(double movepos, double speed, double accel,
                           bool probePos, bool triggered,
                           bool checkTriggered);
    /// Registered via registerAsyncMuxCommand; co_awaits the
    /// STOP_ON_ENDSTOP homing move so the g-code stream blocks exactly
    /// like upstream's synchronous do_homing_move.
    Task<void> cmdManualStepper(GcodeCommand& gcmd);
    /// Upstream command_with_gcode_axis.
    void commandWithGcodeAxis(GcodeCommand& gcmd);

    /// Upstream calc_position(stepper_positions).
    Coord calcPosition(const StepperPositions& stepperPositions) const;

    Printer* printer_ = nullptr;
    motion::MotionQueuing* motionQueuing_ = nullptr;
    motion::TrapQ* trapq_ = nullptr;

    std::string name_;
    bool canHome_ = false;
    /// Rail object when endstop_pin configured; single MCUStepper
    /// otherwise (upstream self.rail is either object).
    std::shared_ptr<GenericPrinterRail> rail_;
    std::shared_ptr<MCUStepper> singleStepper_;
    std::vector<MCUStepper*> steppers_;
    /// Upstream self.rail.get_name() used by calc_position.
    std::string railName_;

    double velocity_ = 5.;
    double accel_ = 0.;
    double homingAccel_ = 0.;
    double nextCmdTime_ = 0.;
    double commandedPos_ = 0.;
    std::optional<double> posMin_, posMax_;

    // Extra-axis / gcode-axis state (upstream attributes).
    std::string axisGcodeId_;
    double instantCornerV_ = 0.;
    double gaxisLimitVelocity_ = 0., gaxisLimitAccel_ = 0.;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MANUAL_STEPPER_HPP
