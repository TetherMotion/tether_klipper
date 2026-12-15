#pragma once

/**
 * @file AxisTwistCompensation.hpp
 * @brief KLIPPY host port of klippy/extras/axis_twist_compensation.py —
 *        the [axis_twist_compensation] module and its
 *        AXIS_TWIST_COMPENSATION_CALIBRATE wizard.
 *
 * Upstream registers a `probe:update_results` event handler that mutates
 * the live ProbeResult list in place (bed_z += interpolated offset).
 * StatusValue EventArgs cannot carry mutable C++ objects, so the
 * adjustment is registered through Printer::addProbeResultAdjuster and
 * applied at the same point — after results are pulled, before they are
 * reported — on both the endstop-probe and eddy-current probe paths.
 */

#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ManualProbe.hpp" // ProbeResult
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp" // Task

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class Printer;
class PrinterProbe;
class ToolHead;

/// Upstream axis_twist_compensation.AxisTwistCompensation.
class AxisTwistCompensation : public PrinterObject {
public:
    explicit AxisTwistCompensation(ConfigWrapper& config);

    /// Upstream clear_compensations(axis=None/'X'/'Y').
    void clearCompensations(const std::optional<char>& axis);

    /**
     * Upstream _update_z_compensation_value: adds the interpolated
     * X- and Y-axis twist offsets to each result's bed_z.
     */
    void updateZCompensationValue(std::vector<ProbeResult>& poslist);

private:
    /// Upstream _get_interpolated_z_compensation (bed_mesh.constrain +
    /// bed_mesh.lerp).
    double getInterpolatedZCompensation(
        double coord, const std::vector<double>& zCompensations,
        double compStart, double compEnd) const;

    /// Upstream Calibrater — nested so it can reach the compensation
    /// fields during _finalize_calibration.
    class Calibrater;

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;

    double horizontalMoveZ_ = 5.;
    double speed_ = 50.;

    std::optional<double> calibrateStartX_, calibrateEndX_, calibrateY_;
    std::optional<double> calibrateStartY_, calibrateEndY_, calibrateX_;
    std::vector<double> zCompensations_, zyCompensations_;
    std::optional<double> compensationStartX_, compensationEndX_;
    std::optional<double> compensationStartY_, compensationEndY_;

    std::unique_ptr<Calibrater> calibrater_;
};

/// Module registration for the [axis_twist_compensation] section.
void registerAxisTwistCompensationModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
