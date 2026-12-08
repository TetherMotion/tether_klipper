#ifndef TETHER_KLIPPER_HOST_MCU_STEPPER_HPP
#define TETHER_KLIPPER_HOST_MCU_STEPPER_HPP

// MCU_stepper — port of upstream klippy/stepper.py MCU_stepper
// (pinned Klipper commit).  Per-stepper-motor MCU state: syncemitter,
// stepcompress queue, itersolve kinematics binding, commanded/mcu
// position tracking, and homing-end reset.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuEndstop.hpp" // TriggerStepper
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/motion/StepperSync.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

namespace tether::klipper::motion {
struct StepperKinematics;
class StepCompress;
class MotionQueuing;
}

namespace tether::klipper::host {

class Mcu;
class Printer;
class ConfigWrapper;

/// Upstream stepper.py module constants.
inline constexpr double kMinBothEdgeDuration = 0.000000500;
inline constexpr double kMinOptimizedBothEdgeDuration = 0.000000150;
inline constexpr double kMaxStepcompressError = 0.000025;

class MCUStepper : public TriggerStepper, public PrinterObject {
public:
    /**
     * @param config           ConfigWrapper bound to the stepper section
     *                         (e.g. "stepper_x").
     * @param stepPinParams    lookup_pin result for step_pin.
     * @param dirPinParams     lookup_pin result for dir_pin.
     * @param rotationDist     rotation_distance (mm or radians).
     * @param stepsPerRotation full_steps_per_rotation * microsteps * gearing.
     * @param stepPulseDuration optional step_pulse_duration (seconds).
     * @param unitsInRadians   distances are radians, not millimeters.
     */
    MCUStepper(ConfigWrapper& config, const PinParams& stepPinParams,
               const PinParams& dirPinParams, double rotationDist,
               double stepsPerRotation,
               std::optional<double> stepPulseDuration,
               bool unitsInRadians);
    ~MCUStepper() override;
    MCUStepper(const MCUStepper&) = delete;
    MCUStepper& operator=(const MCUStepper&) = delete;

    // -- TriggerStepper -------------------------------------------------------
    Mcu* getMcu() const override { return &mcu_; }
    int getOid() const override { return oid_; }
    const std::string& getName() const override { return name_; }
    void noteHomingEnd() override;

    // -- Identity / units -----------------------------------------------------
    /// Upstream get_name(short).
    std::string getNameShort() const;
    /// Upstream units_in_radians.
    bool unitsInRadians() const { return unitsInRadians_; }
    /// Upstream get_pulse_duration -> (pulse_duration, step_both_edge).
    std::pair<std::optional<double>, bool> getPulseDuration() const
    {
        return {stepPulseDuration_, stepBothEdge_};
    }
    /// Upstream setup_default_pulse_duration.
    void setupDefaultPulseDuration(double pulseDuration,
                                   bool stepBothEdge);

    // -- Kinematics binding ----------------------------------------------------
    /// Upstream setup_itersolve with the Cartesian allocator
    /// ('cartesian_stepper_alloc', axis).
    void setupItersolveCartesian(char axis);
    /// Deleter for StepperKinematics; must match the allocator that
    /// produced the object (e.g. cartesianStepperFree).  nullptr means
    /// the stepper does not own the object (shared/borrowed kinematics,
    /// as used by force_move).
    using SkFreeFn = void (*)(motion::StepperKinematics*);
    /// Previous kinematics handle returned by setStepperKinematics.
    struct SkHandle {
        motion::StepperKinematics* sk = nullptr;
        SkFreeFn freeFn = nullptr;
    };
    /// Generic form: adopt an already-allocated StepperKinematics.
    /// Returns the previous kinematics (caller frees via its freeFn, as
    /// upstream returns old_sk).
    SkHandle setStepperKinematics(motion::StepperKinematics* sk,
                                  SkFreeFn freeFn);
    motion::StepperKinematics* getStepperKinematics() const
    {
        return stepperKinematics_;
    }

    // -- Rotation distance ------------------------------------------------------
    std::pair<double, double> getRotationDistance() const
    {
        return {rotationDist_, stepsPerRotation_};
    }
    double getStepDist() const { return stepDist_; }
    void setRotationDistance(double rotationDist);

    // -- Direction ----------------------------------------------------------------
    std::pair<bool, bool> getDirInverted() const
    {
        return {invertDir_ != 0, origInvertDir_ != 0};
    }
    void setDirInverted(bool invertDir);

    // -- Position tracking ---------------------------------------------------------
    /// Upstream calc_position_from_coord(coord[0..2]).
    double calcPositionFromCoord(double x, double y, double z) const;
    /// Upstream set_position(coord[0..2]).
    void setPosition(double x, double y, double z);
    /// Upstream get_commanded_position.
    double getCommandedPosition() const;
    /// Upstream get_mcu_position (rounds to nearest step).
    int64_t getMcuPosition(std::optional<double> cmdPos = std::nullopt) const;
    /// Upstream get_past_mcu_position(print_time).
    int64_t getPastMcuPosition(double printTime) const;
    /// Upstream mcu_to_commanded_position.
    double mcuToCommandedPosition(int64_t mcuPos) const;
    /// Upstream dump_steps -> (records, count).
    std::vector<motion::PullHistorySteps> dumpSteps(int max,
                                                    uint64_t startClock,
                                                    uint64_t endClock) const;

    // -- Trapq / active callbacks --------------------------------------------------
    /// Upstream get_trapq / set_trapq.
    motion::TrapQ* getTrapq() const { return trapq_; }
    motion::TrapQ* setTrapq(motion::TrapQ* tq);

    /// Upstream add_active_callback: cb receives the print time of the
    /// first move likely to activate this stepper (0 when flushed).
    void addActiveCallback(std::function<void(double)> cb);

    /// Upstream is_active_axis.
    bool isActiveAxis(char axis) const;

    // -- Internals exposed for tests / glue ----------------------------------------
    motion::SyncEmitter* syncemitter() const { return syncemitter_; }
    motion::StepCompress* stepcompress() const { return stepqueue_; }
    motion::MotionQueuing* motionQueuing() const { return motionQueuing_; }
    double mcuPositionOffset() const { return mcuPositionOffsetDist_; }
    void queryMcuPosition();

private:
    /// Upstream _build_config (registered as config callback).
    void buildConfig();
    /// Upstream _set_mcu_position.
    void setMcuPosition(int64_t mcuPos);
    /// Upstream _check_active flush callback.
    void checkActive(double mustFlushTime, double maxStepGenTime);
    /// Coroutine form of upstream _query_mcu_position.
    host::Task<void> queryMcuPositionTask();

    ConfigWrapper* config_ = nullptr;
    std::string name_;
    double rotationDist_ = 0.;
    double stepsPerRotation_ = 0.;
    std::optional<double> stepPulseDuration_;
    bool unitsInRadians_ = false;
    double stepDist_ = 0.;

    Mcu& mcu_;
    int oid_ = 0;
    motion::SyncEmitter* syncemitter_ = nullptr;
    motion::StepCompress* stepqueue_ = nullptr;
    motion::MotionQueuing* motionQueuing_ = nullptr;
    motion::StepperKinematics* stepperKinematics_ = nullptr;
    SkFreeFn stepperKinematicsFree_ = nullptr;
    motion::TrapQ* trapq_ = nullptr;

    int invertStep_ = 0;
    int invertDir_ = 0;
    int origInvertDir_ = 0;
    bool stepBothEdge_ = false;
    bool reqStepBothEdge_ = false;
    double mcuPositionOffsetDist_ = 0.;

    uint32_t resetCmdTag_ = 0;
    uint32_t stepCmdTag_ = 0;
    uint32_t dirCmdTag_ = 0;
    std::optional<McuQueryCommand> getPositionCmd_;
    std::vector<host::Task<void>> mcuPositionQueries_;
    std::string stepPinName_, dirPinName_;

    std::vector<std::function<void(double)>> activeCallbacks_;
    std::optional<size_t> flushCallbackId_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MCU_STEPPER_HPP
