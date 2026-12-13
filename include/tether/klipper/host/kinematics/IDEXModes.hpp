#ifndef TETHER_KLIPPER_HOST_KINEMATICS_IDEX_MODES_HPP
#define TETHER_KLIPPER_HOST_KINEMATICS_IDEX_MODES_HPP

// IDEX dual-carriage mode support — port of upstream
// klippy/kinematics/idex_modes.py (pinned Klipper commit): the
// DualCarriages manager (SET_DUAL_CARRIAGE / SAVE_DUAL_CARRIAGE_STATE /
// RESTORE_DUAL_CARRIAGE_STATE g-code commands, carriage mode state
// save/restore, kinematics range computation) and DualCarriagesRail
// (per-rail PRIMARY/COPY/MIRROR/INACTIVE transform state applied to the
// steppers' itersolve kinematics via kin_idex.c).

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Rail.hpp"

namespace tether::klipper::motion {
struct StepperKinematics;
}

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Printer;

/// Upstream idex_modes mode strings.
inline constexpr const char* kDcInactive = "INACTIVE";
inline constexpr const char* kDcPrimary = "PRIMARY";
inline constexpr const char* kDcCopy = "COPY";
inline constexpr const char* kDcMirror = "MIRROR";

/// Upstream DualCarriagesRail — transform state for one physical rail
/// paired with its dual carriage rail.
class DualCarriagesRail {
public:
    DualCarriagesRail(Printer& printer, GenericPrinterRail* rail,
                      GenericPrinterRail* dualRail, int axis,
                      std::optional<double> safeDist, bool active);

    /// Upstream get_name.
    std::string getName() const { return rail_->getName(); }
    GenericPrinterRail* rail() const { return rail_; }
    GenericPrinterRail* dualRail() const { return dualRail_; }
    int axis() const { return axis_; }
    const std::optional<double>& safeDist() const { return safeDist_; }
    const std::string& mode() const { return mode_; }
    bool isActive() const { return mode_ != kDcInactive; }

    /// Upstream get_axis_position(position).
    double getAxisPosition(const Coord& position) const
    {
        return position[axis_] * scale_ + offset_;
    }
    /// Upstream apply_transform.
    void applyTransform();
    /// Upstream activate(mode, position, old_position).
    void activate(const std::string& mode, const Coord& position,
                  const std::optional<Coord>& oldPosition = std::nullopt);
    /// Upstream inactivate(position).
    void inactivate(const Coord& position);
    /// Upstream override_axis_scaling(new_scale, position).
    void overrideAxisScaling(double newScale, const Coord& position);

    double scale() const { return scale_; }
    double offset() const { return offset_; }

private:
    Printer* printer_ = nullptr;
    GenericPrinterRail* rail_ = nullptr;
    GenericPrinterRail* dualRail_ = nullptr;
    /// Upstream self.sks — the (dual-carriage-wrapped) stepper
    /// kinematics of this rail's steppers, captured after wrapping.
    std::vector<motion::StepperKinematics*> sks_;
    int axis_ = 0;
    std::optional<double> safeDist_;
    std::string mode_ = kDcInactive;
    double offset_ = 0.;
    double scale_ = 0.;
};

/// Upstream idex_modes.DualCarriages — registered as the
/// 'dual_carriage' printer object.
class DualCarriages : public PrinterObject {
public:
    /**
     * @param primaryRails rails for the primary carriages (one per
     *        configured dual-carriage pair position).
     * @param dualRails    matching second-carriage rails (nullptr = none).
     * @param axes         cartesian axis index (0=x, 1=y) per entry.
     * @param safeDist     per-entry safe distance (nullopt = auto).
     */
    DualCarriages(Printer& printer,
                  const std::vector<GenericPrinterRail*>& primaryRails,
                  const std::vector<GenericPrinterRail*>& dualRails,
                  const std::vector<int>& axes,
                  const std::vector<std::optional<double>>& safeDist);
    ~DualCarriages() override;
    /// Restore wrapped steppers' original kinematics while every printer
    /// object is still alive (called by ~Printer before teardown).
    void preDestroy() override;

    /// Upstream self.printer.add_object('dual_carriage', self) plus
    /// construction — returns the shared instance (ctor cannot
    /// self-register because it is not yet owned).
    static std::shared_ptr<DualCarriages> create(
        Printer& printer,
        const std::vector<GenericPrinterRail*>& primaryRails,
        const std::vector<GenericPrinterRail*>& dualRails,
        const std::vector<int>& axes,
        const std::vector<std::optional<double>>& safeDist);

    /// Upstream get_axes.
    const std::vector<int>& getAxes() const { return axes_; }
    /// Upstream get_primary_rail(axis).
    GenericPrinterRail* getPrimaryRail(int axis) const;
    /// Upstream get_dc_rail_wrapper(rail).
    DualCarriagesRail* getDcRailWrapper(GenericPrinterRail* rail) const;
    /// Upstream get_transform(rail) -> (scale, offset).
    std::pair<double, double> getTransform(GenericPrinterRail* rail) const;
    /// Upstream is_active(rail).
    bool isActive(GenericPrinterRail* rail) const;
    /// Upstream toggle_active_dc_rail(target_dc).
    void toggleActiveDcRail(DualCarriagesRail* targetDc);
    /// Upstream home(homing_state, axis) — coroutine form.
    Task<void> home(HomingState& homingState, int axis);
    /// Upstream get_status(eventtime).
    StatusMap getStatus(double eventtime) override;
    /// Upstream get_kin_range(toolhead, axis).
    std::pair<double, double> getKinRange(ToolHead& toolhead, int axis);
    /// Upstream get_dc_order(first_dc, second_dc).
    static int getDcOrder(const DualCarriagesRail* firstDc,
                          const DualCarriagesRail* secondDc);
    /// Upstream activate_dc_mode(dc, mode).
    void activateDcMode(DualCarriagesRail* dc, const std::string& mode);
    /// Upstream save_dual_carriage_state.
    struct SavedState {
        std::map<std::string, std::string> carriageModes;
        std::map<std::string, double> carriagePositions;
        Coord toolheadPosition;
    };
    SavedState saveDualCarriageState();
    /// Upstream restore_dual_carriage_state (synchronous upstream).
    void restoreDualCarriageState(const SavedState& savedState,
                                  bool move, double moveSpeed);

    // G-code command handlers (upstream cmd_*).
    void cmdSetDualCarriage(GcodeCommand& gcmd);
    void cmdSaveDualCarriageState(GcodeCommand& gcmd);
    void cmdRestoreDualCarriageState(GcodeCommand& gcmd);

private:
    void initSteppers(
        const std::vector<GenericPrinterRail*>& rails);
    void handleReady();

    Printer* printer_ = nullptr;
    std::vector<std::unique_ptr<DualCarriagesRail>> primaryRails_;
    std::vector<std::unique_ptr<DualCarriagesRail>> dualRails_;
    /// Upstream dc_rails OrderedDict (name -> rail, insertion order).
    std::vector<std::pair<std::string, DualCarriagesRail*>> dcRails_;
    std::map<std::string, SavedState> savedStates_;
    std::vector<int> axes_;

    /// Steppers wrapped by _init_steppers, with their original
    /// kinematics handles kept alive for the wrapper callbacks and
    /// restored on destruction.
    struct WrappedStepper {
        MCUStepper* stepper = nullptr;
        MCUStepper::SkHandle origSk;
    };
    std::vector<WrappedStepper> wrappedSteppers_;
    /// Guards the one-shot kinematics restore (preDestroy + dtor).
    bool steppersRestored_ = false;
    void restoreWrappedSteppers();
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_KINEMATICS_IDEX_MODES_HPP
