// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file ZThermalAdjust.hpp
 * @brief Port of klippy/extras/z_thermal_adjust.py — real-time Z
 *        adjustment from a thermal probe (frame thermal expansion
 *        compensation) via a gcode_move transform.
 */

#pragma once

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class Printer;
class GcodeDispatch;
class GcodeCommand;
class TemperatureSensor;

/**
 * @brief Upstream ZThermalAdjuster — MoveTransform + ITempSource.
 *
 * Registers a move transform on gcode_move that shifts Z by
 * -temp_coeff * (smoothed_temp - ref_temperature), clamped to one
 * stepper step and max_z_adjustment, disabled above z_adjust_off_above.
 * The reference temperature is captured when Z finishes homing
 * (homing:home_rails_end with axis 2) unless overridden via
 * SET_Z_THERMAL_ADJUST REF_TEMP=.
 */
class ZThermalAdjust : public PrinterObject,
                       public ITempSource,
                       public MoveTransform {
public:
    /// Upstream KELVIN_TO_CELSIUS.
    static constexpr double kKelvinToCelsius = -273.15;

    explicit ZThermalAdjust(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;

    // -- ITempSource (upstream get_temp) -----------------------------------
    std::pair<double, double> getTemp(double eventtime) override;

    // -- MoveTransform -------------------------------------------------------
    /// Upstream move(newpos, speed): applies last_z_adjust_mm to
    /// Z-only/extrusion moves, calc_adjust otherwise.
    void move(const Coord& newPos, double speed) override;
    /// Upstream get_position: unadjusts the downstream position and
    /// refreshes last_position with the adjusted value.
    Coord getPosition() const override;

private:
    void handleConnect();
    /// Upstream handle_homing_move_end(homing_state, rails): captures
    /// the smoothed temperature as reference when Z (axis 2) homes.
    void handleHomeRailsEnd(const EventArgs& args);
    /// Upstream temperature_callback(read_time, temp).
    void temperatureCallback(double readTime, double temp);
    /// Upstream cmd_SET_Z_THERMAL_ADJUST.
    void cmdSetZThermalAdjust(GcodeCommand& gcmd);

    /// Upstream calc_adjust — mutates z_adjust_mm_ (const members are
    /// mutable: MoveTransform::getPosition is const).
    Coord calcAdjust(const Coord& pos) const;
    /// Upstream calc_unadjust.
    Coord calcUnadjust(const Coord& pos) const;

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;

    // Config
    double tempCoeff_ = 0.;
    double offAboveZ_ = 0.;
    double maxZAdjustMm_ = 0.;
    double smoothTime_ = 0.;
    double invSmoothTime_ = 0.;
    double minTemp_ = 0.;
    double maxTemp_ = 0.;

    // Sensor + smoothing state
    std::shared_ptr<TemperatureSensor> sensor_;
    double lastTemp_ = 0.;
    double measuredMin_ = 0.;
    double measuredMax_ = 0.;
    double smoothedTemp_ = 0.;
    double lastTempTime_ = 0.;
    double refTemperature_ = 0.;
    bool refTempOverride_ = false;

    // Transform state (mutable: get_position() runs calc_adjust).
    mutable double zAdjustMm_ = 0.;
    mutable double lastZAdjustMm_ = 0.;
    bool adjustEnable_ = true;
    /// Upstream self.last_position — refreshed by get_position() as well
    /// as move() (mutable: MoveTransform::getPosition is const).
    mutable Coord lastPosition_{0., 0., 0., 0.};
    MoveTransform* nextTransform_ = nullptr;
    double zStepDist_ = 0.;
};

/// Register the 'z_thermal_adjust' module (upstream load_config).
void registerZThermalAdjustModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
