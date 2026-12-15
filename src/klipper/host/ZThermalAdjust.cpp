#include "tether/klipper/host/ZThermalAdjust.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

ZThermalAdjust::ZThermalAdjust(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();

    // Get config parameters, convert to SI units where necessary.
    tempCoeff_ =
        config.getFloatOr("temp_coeff", 0., -1., 1.).value_or(0.);
    offAboveZ_ = config.getFloatOr("z_adjust_off_above", 99999999.)
                     .value_or(99999999.);
    maxZAdjustMm_ =
        config.getFloatOr("max_z_adjustment", 99999999.)
            .value_or(99999999.);

    // Register printer events.
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "homing:home_rails_end",
        [this](const EventArgs& args) -> StatusValue {
            handleHomeRailsEnd(args);
            return statusNull();
        });

    // Setup temperature sensor.
    smoothTime_ = config.getFloatOr("smooth_time", 2., std::nullopt,
                                    std::nullopt, 0.)
                      .value_or(2.);
    invSmoothTime_ = 1. / smoothTime_;
    minTemp_ = config.getFloat("min_temp", kKelvinToCelsius);
    maxTemp_ = config.getFloat("max_temp", std::nullopt, std::nullopt,
                               minTemp_);
    auto pheatersObj = printer_->loadObject(config, "heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(pheatersObj.get());
    if (!pheaters)
        throw ConfigError("heaters object not available");
    sensor_ = pheaters->setupSensor(config);
    sensor_->setupMinMax(minTemp_, maxTemp_);
    sensor_->setupCallback(
        [this](double readTime, double temp) {
            temperatureCallback(readTime, temp);
        });
    pheaters->registerSensor(config, this);

    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("z_thermal_adjust requires the 'gcode' object");

    // Register gcode commands.
    gcode_->registerCommand(
        "SET_Z_THERMAL_ADJUST",
        [this](GcodeCommand& g) { cmdSetZThermalAdjust(g); }, false,
        "Set/query Z Thermal Adjust parameters.");
}

void ZThermalAdjust::handleConnect()
{
    // Called after all printer objects are instantiated.
    auto thObj = printer_->lookupObject("toolhead", nullptr);
    auto* toolhead = dynamic_cast<ToolHead*>(thObj.get());
    if (!toolhead)
        throw ConfigError("toolhead object not available");
    auto gcmObj = printer_->lookupObject("gcode_move", nullptr);
    auto* gcodeMove = dynamic_cast<GCodeMove*>(gcmObj.get());
    if (!gcodeMove)
        throw ConfigError("gcode_move object not available");

    // Register move transformation.
    nextTransform_ = gcodeMove->setMoveTransform(this, /*force=*/true);

    // Pull Z step distance for minimum adjustment increment.
    Kinematics* kin = toolhead->getKinematics();
    if (!kin)
        throw ConfigError("toolhead kinematics not available");
    bool found = false;
    for (MCUStepper* stepper : kin->getSteppers()) {
        if (stepper->getName() == "stepper_z") {
            zStepDist_ = stepper->getStepDist();
            found = true;
            break;
        }
    }
    if (!found)
        throw ConfigError(
            "z_thermal_adjust requires a 'stepper_z' stepper");
}

StatusMap ZThermalAdjust::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["temperature"] = statusDouble(smoothedTemp_);
    out.items["measured_min_temp"] =
        statusDouble(std::round(measuredMin_ * 100.) / 100.);
    out.items["measured_max_temp"] =
        statusDouble(std::round(measuredMax_ * 100.) / 100.);
    out.items["current_z_adjust"] = statusDouble(zAdjustMm_);
    out.items["z_adjust_ref_temperature"] =
        statusDouble(refTemperature_);
    out.items["enabled"] = statusBool(adjustEnable_);
    return out;
}

void ZThermalAdjust::handleHomeRailsEnd(const EventArgs& args)
{
    // Set reference temperature after Z homing.  args[0] carries the
    // homed axis indices as a status array (KLIPPY-035 contract).
    if (args.empty())
        return;
    const auto* list =
        std::get_if<std::unique_ptr<StatusList>>(&args[0].data);
    if (!list || !*list)
        return;
    for (const auto& item : (*list)->items) {
        const auto* axis = std::get_if<int64_t>(&item.data);
        if (axis != nullptr && *axis == 2) {
            refTemperature_ = smoothedTemp_;
            refTempOverride_ = false;
            zAdjustMm_ = 0.;
            return;
        }
    }
}

Coord ZThermalAdjust::calcAdjust(const Coord& pos) const
{
    // Z adjustment calculation.
    if (pos.size() >= 3 && pos[2] < offAboveZ_) {
        const double deltaT = smoothedTemp_ - refTemperature_;

        // Calculate Z adjustment.
        const double adjust = -tempCoeff_ * deltaT;

        // compute sign (+1 or -1) for maximum offset setting
        const double sign = (adjust <= 0.) ? -1. : 1.;

        // Don't apply adjustments smaller than step distance.
        if (std::abs(adjust - zAdjustMm_) > zStepDist_)
            zAdjustMm_ = (std::abs(maxZAdjustMm_ * sign) <=
                                  std::abs(adjust))
                             ? maxZAdjustMm_ * sign
                             : adjust;
    }

    // Apply Z adjustment.
    Coord out = pos;
    if (pos.size() >= 3)
        out[2] = pos[2] + zAdjustMm_;
    lastZAdjustMm_ = zAdjustMm_;
    return out;
}

Coord ZThermalAdjust::calcUnadjust(const Coord& pos) const
{
    // Remove Z adjustment.
    Coord out = pos;
    if (pos.size() >= 3)
        out[2] = pos[2] - zAdjustMm_;
    return out;
}

Coord ZThermalAdjust::getPosition() const
{
    if (nextTransform_ == nullptr)
        throw ConfigError("gcode_move transform not initialized");
    const Coord position = calcUnadjust(nextTransform_->getPosition());
    lastPosition_ = calcAdjust(position);
    return position;
}

void ZThermalAdjust::move(const Coord& newPos, double speed)
{
    if (nextTransform_ == nullptr)
        throw ConfigError("gcode_move transform not initialized");
    // don't apply to extrude only moves or when disabled
    const bool xySame = newPos.size() >= 2 && lastPosition_.size() >= 2 &&
                        newPos[0] == lastPosition_[0] &&
                        newPos[1] == lastPosition_[1];
    if (xySame || !adjustEnable_) {
        const double z = (newPos.size() >= 3)
                             ? newPos[2] + lastZAdjustMm_
                             : 0.;
        Coord adjusted{newPos.size() > 0 ? newPos[0] : 0.,
                       newPos.size() > 1 ? newPos[1] : 0., z,
                       newPos.size() > 3 ? newPos[3] : 0.};
        nextTransform_->move(adjusted, speed);
    } else {
        nextTransform_->move(calcAdjust(newPos), speed);
    }
    lastPosition_ = newPos;
}

void ZThermalAdjust::temperatureCallback(double readTime, double temp)
{
    // Called everytime the Z adjust thermistor is read.
    const double timeDiff = readTime - lastTempTime_;
    lastTemp_ = temp;
    lastTempTime_ = readTime;
    const double tempDiff = temp - smoothedTemp_;
    const double adjTime = std::min(timeDiff * invSmoothTime_, 1.);
    smoothedTemp_ += tempDiff * adjTime;
    measuredMin_ = std::min(measuredMin_, smoothedTemp_);
    measuredMax_ = std::max(measuredMax_, smoothedTemp_);
}

std::pair<double, double> ZThermalAdjust::getTemp(double /*eventtime*/)
{
    return {smoothedTemp_, 0.};
}

std::pair<bool, std::string> ZThermalAdjust::stats(double /*eventtime*/)
{
    return {false, std::format("z_thermal_adjust: temp={:.1f}",
                               smoothedTemp_)};
}

void ZThermalAdjust::cmdSetZThermalAdjust(GcodeCommand& gcmd)
{
    std::optional<int64_t> enable;
    if (gcmd.params().find("ENABLE") != nullptr)
        enable = gcmd.getInt("ENABLE", 0, 0, 1);
    std::optional<double> coeff;
    if (gcmd.params().find("TEMP_COEFF") != nullptr)
        coeff = gcmd.getFloat("TEMP_COEFF", 0., -1., 1.);
    std::optional<double> refTemp;
    if (gcmd.params().find("REF_TEMP") != nullptr)
        refTemp = gcmd.getFloat("REF_TEMP", 0., kKelvinToCelsius);

    if (refTemp.has_value()) {
        refTemperature_ = *refTemp;
        refTempOverride_ = true;
    }
    if (coeff.has_value())
        tempCoeff_ = *coeff;
    if (enable.has_value() && *enable != (adjustEnable_ ? 1 : 0)) {
        adjustEnable_ = (*enable != 0);
        auto gcmObj = printer_->lookupObject("gcode_move", nullptr);
        if (auto* gcodeMove = dynamic_cast<GCodeMove*>(gcmObj.get()))
            gcodeMove->resetLastPosition();
    }

    const std::string state =
        adjustEnable_ ? "1 (enabled)" : "0 (disabled)";
    const std::string overrideStr =
        refTempOverride_ ? " (manual)" : "";
    const std::string msg = std::format(
        "enable: {}\n"
        "temp_coeff: {:.6f} mm/degC\n"
        "ref_temp: {:.2f} degC{}\n"
        "-------------------\n"
        "Current Z temp: {:.2f} degC\n"
        "Applied Z adjustment: {:.4f} mm",
        state, tempCoeff_, refTemperature_, overrideStr,
        smoothedTemp_, zAdjustMm_);
    gcmd.responder()->respondInfo(msg);
}

void registerZThermalAdjustModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "z_thermal_adjust", ModuleKind::Singleton,
        [](ConfigWrapper& config) {
            return std::make_shared<ZThermalAdjust>(config);
        });
}

} // namespace tether::klipper::host
