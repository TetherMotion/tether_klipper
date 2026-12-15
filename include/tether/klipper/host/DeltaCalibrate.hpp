#pragma once

/**
 * @file DeltaCalibrate.hpp
 * @brief Host2 'delta_calibrate' module — port of
 * klippy/extras/delta_calibrate.py: DELTA_CALIBRATE probe-point
 * calibration and DELTA_ANALYZE extended (tower-object) calibration for
 * delta kinematics, including the mathutil coordinate-descent solver.
 */

#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class Kinematics;
class ModuleRegistry;
class Printer;
class ToolHead;

/// (z_offset, stable_position) pair used by probe/manual heights.
using DeltaHeightEntry =
    std::pair<double, std::array<double, 3>>;
/// (distance, stable_position1, stable_position2) measurement.
using DeltaDistanceEntry =
    std::tuple<double, std::array<double, 3>, std::array<double, 3>>;

namespace detail {

/// Upstream mathutil constants for the calibration object
/// (docs/prints/calibrate_size.stl).
inline constexpr double kDeltaMeasureOuterRadius = 65.;
inline constexpr double kDeltaMeasureRidgeRadius = 5. - .5;
inline constexpr double kDeltaMeasureWeight = 0.5;
inline const std::vector<double> kDeltaMeasureAngles = {210., 270.,
                                                        330., 30.,
                                                        90.,  150.};

/**
 * @brief Upstream measurements_to_distances — convert DELTA_ANALYZE
 * distance/pillar measurements into (distance, stable_pos1,
 * stable_pos2) entries via the calibration duck type's
 * calc_stable_position (DeltaCalibration / RotaryDeltaCalibration).
 */
template<typename CalibT>
std::vector<DeltaDistanceEntry> deltaMeasurementsToDistances(
    const std::map<std::string, std::vector<double>>& mp,
    const CalibT& dp)
{
    const double scale = mp.at("SCALE")[0];
    const auto& cpw = mp.at("CENTER_PILLAR_WIDTHS");
    const std::vector<double> centerWidths = {cpw[0], cpw[2], cpw[1],
                                              cpw[0], cpw[2], cpw[1]};
    std::vector<double> centerDists(6), outerDists(6);
    for (int i = 0; i < 6; ++i) {
        centerDists[i] = mp.at("CENTER_DISTS")[i] - centerWidths[i];
        outerDists[i] =
            mp.at("OUTER_DISTS")[i] - mp.at("OUTER_PILLAR_WIDTHS")[i];
    }
    // Convert angles in degrees to an XY multiplier.
    std::vector<std::pair<double, double>> xyAngles;
    xyAngles.reserve(6);
    for (double deg : kDeltaMeasureAngles) {
        const double r = deg * M_PI / 180.;
        xyAngles.emplace_back(std::cos(r), std::sin(r));
    }
    // Stable positions for center measurements.
    const double innerRidge = kDeltaMeasureRidgeRadius * scale;
    const double outerRidge =
        (kDeltaMeasureOuterRadius + kDeltaMeasureRidgeRadius) * scale;
    std::vector<Coord> innerPos, outerPos;
    for (const auto& [ax, ay] : xyAngles) {
        innerPos.push_back(Coord{ax * innerRidge, ay * innerRidge, 0.});
        outerPos.push_back(Coord{ax * outerRidge, ay * outerRidge, 0.});
    }
    std::vector<DeltaDistanceEntry> out;
    out.reserve(12);
    for (int i = 0; i < 6; ++i)
        out.emplace_back(centerDists[i],
                         dp.calcStablePosition(innerPos[i]),
                         dp.calcStablePosition(outerPos[i]));
    // Positions of outer measurements.
    const double outerCenter = kDeltaMeasureOuterRadius * scale;
    std::vector<std::pair<double, double>> startPos;
    for (const auto& [ax, ay] : xyAngles)
        startPos.emplace_back(ax * outerCenter, ay * outerCenter);
    std::vector<std::pair<double, double>> shiftedAngles;
    for (int i = 2; i < 8; ++i)
        shiftedAngles.push_back(xyAngles[i % 6]);
    std::vector<Coord> firstPos, secondPos;
    for (int i = 0; i < 6; ++i) {
        const auto& [ax, ay] = shiftedAngles[i];
        const auto& [spx, spy] = startPos[i];
        firstPos.push_back(Coord{ax * innerRidge + spx,
                                 ay * innerRidge + spy, 0.});
        secondPos.push_back(Coord{ax * outerRidge + spx,
                                  ay * outerRidge + spy, 0.});
    }
    for (int i = 0; i < 6; ++i)
        out.emplace_back(outerDists[i],
                         dp.calcStablePosition(firstPos[i]),
                         dp.calcStablePosition(secondPos[i]));
    return out;
}

/**
 * @brief Upstream mathutil.coordinate_descent as a reactor Task —
 * periodic yields keep gcode/reactor live (upstream ran the descent
 * in a subprocess) and emit "Working on calibration..." reports.
 */
Task<std::map<std::string, double>> deltaCoordinateDescent(
    Reactor& reactor, Printer& printer, GcodeDispatch* gcode,
    const std::vector<std::string>& adjParams,
    std::map<std::string, double> params,
    const std::function<double(const std::map<std::string, double>&)>&
        errorFunc);

} // namespace detail

/**
 * @brief Upstream DeltaCalibrate — probes default/scattered points,
 * fits delta parameters via coordinate descent, persists state through
 * configfile autosave.
 */
class PrinterDeltaCalibrate : public PrinterObject {
public:
    explicit PrinterDeltaCalibrate(ConfigWrapper& config);

private:
    void handleConnect();
    void cmdDeltaCalibrate(GcodeCommand& gcmd);
    void cmdDeltaAnalyze(GcodeCommand& gcmd);

    /// Upstream probe_finalize(positions) -> "" (never "retry").
    std::string probeFinalize(const std::vector<ProbeResult>& positions);
    /// Upstream calculate_params — coroutine so the coordinate descent
    /// can yield to the reactor like upstream's background process.
    /// Vectors are taken BY VALUE: callers pass locals that would
    /// dangle across the descent's suspensions otherwise.
    Task<void> calculateParams(
        std::vector<DeltaHeightEntry> probePositions,
        std::vector<DeltaDistanceEntry> distances);
    /// calculate_params body, templated on the calibration duck type
    /// (DeltaCalibration / RotaryDeltaCalibration).
    template<typename CalibT>
    Task<void> calculateParamsImpl(
        const CalibT* odp,
        const std::vector<DeltaHeightEntry>& probePositions,
        const std::vector<DeltaDistanceEntry>& distances);
    void addManualHeight(double height);
    void doExtendedCalibration();

    /// calc_stable_position through whichever calibration is active
    /// (DeltaCalibration / RotaryDeltaCalibration dispatch, upstream
    /// duck-typed kin.get_calibration()).
    std::array<double, 3> calcStablePosition(const Coord& coord) const;

    void schedule(Task<void> task)
    {
        // Drop finished tasks so the vector doesn't grow unboundedly.
        std::erase_if(pendingTasks_,
                      [](Task<void>& t) { return t.done(); });
        pendingTasks_.push_back(std::move(task));
    }

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    Kinematics* kin_ = nullptr;
    std::unique_ptr<ProbePointsHelper> probeHelper_;
    std::vector<DeltaHeightEntry> lastProbePositions_;
    std::vector<DeltaHeightEntry> manualHeights_;
    std::vector<DeltaDistanceEntry> lastDistances_;
    /// Upstream delta_analyze_entry — starts as {'SCALE': (1.,)}.
    std::map<std::string, std::vector<double>> deltaAnalyzeEntry_{
        {"SCALE", {1.}}};
    std::vector<Task<void>> pendingTasks_;
};

/// Register the 'delta_calibrate' module (upstream load_config).
void registerDeltaCalibrateModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
