/**
 * @file TemperatureProbe.cpp
 * @brief Upstream temperature_probe.py — probe temperature sensor,
 * drift-calibration commands, and EddyDriftCompensation helper.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <format>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/BedLeveling.hpp" // solveLinearEquations
#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/EddyDriftCompensation.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Probe.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TemperatureProbe.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {

namespace {

constexpr double kKelvinToCelsius = -273.15;
constexpr size_t kDriftSampleCount = 9;
constexpr double kMaxAutoTemp = 99999999.;

std::string lastWord(const std::string& s)
{
    const auto pos = s.find_last_of(' ');
    return pos == std::string::npos ? s : s.substr(pos + 1);
}

std::string secondWord(const std::string& s)
{
    const auto first = s.find(' ');
    if (first == std::string::npos)
        return s;
    const auto second = s.find(' ', first + 1);
    return s.substr(first + 1,
                    second == std::string::npos
                        ? std::string::npos
                        : second - first - 1);
}

/// Upstream temperature_probe.DRIFT_SAMPLE_COUNT.
struct DriftSampleMsg {
    double time = 0., freq = 0., z = 0.;
};

std::vector<DriftSampleMsg> driftExtractMsg(const StatusMap& msg)
{
    std::vector<DriftSampleMsg> out;
    auto it = msg.items.find("data");
    if (it == msg.items.end())
        return out;
    const auto* list =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    if (!list)
        return out;
    auto num = [](const StatusValue& v) -> double {
        if (const auto* d = std::get_if<double>(&v.data))
            return *d;
        if (const auto* i = std::get_if<int64_t>(&v.data))
            return static_cast<double>(*i);
        return 0.;
    };
    for (const StatusValue& rowV : (*list)->items) {
        const auto* row =
            std::get_if<std::unique_ptr<StatusList>>(&rowV.data);
        if (!row || (*row)->items.size() < 3)
            continue;
        out.push_back({num((*row)->items[0]), num((*row)->items[1]),
                       num((*row)->items[2])});
    }
    return out;
}

/// Await @p task inside a fire-and-forget reactor Task, mapping
/// exceptions to the reactor error handler (same pattern as
/// BedLeveling.cpp).
Task<void> runDetached(Printer& printer, Task<void> task)
{
    try
    {
        co_await task;
    }
    catch (const std::exception& e)
    {
        printer.log(std::format("temperature_probe task error: {}",
                                e.what()));
    }
    co_return;
}

} // namespace

// ---------------------------------------------------------------------------
// Polynomial2d
// ---------------------------------------------------------------------------

Polynomial2d Polynomial2d::fit(
    const std::vector<std::pair<double, double>>& coords)
{
    // Upstream mathutil.solve_linear_equations(eqs, ans): a + b*x + c*x*x = y
    std::vector<std::vector<double>> eqs, ans;
    eqs.reserve(coords.size());
    ans.reserve(coords.size());
    for (const auto& [x, y] : coords) {
        eqs.push_back({1., x, x * x});
        ans.push_back({y});
    }
    auto res = solveLinearEquations(eqs, ans);
    if (!res || res->size() < 3 || (*res)[0].empty() ||
        (*res)[1].empty() || (*res)[2].empty())
        throw CommandError("temperature_probe polynomial fit failed");
    return Polynomial2d{(*res)[0][0], (*res)[1][0], (*res)[2][0]};
}

// ---------------------------------------------------------------------------
// ProbeDriftCompensation — upstream EddyDriftCompensation
// ---------------------------------------------------------------------------

ProbeDriftCompensation::ProbeDriftCompensation(
    ConfigWrapper& config, TemperatureProbe& sensor)
    : printer_(config.getPrinter())
    , sensor_(&sensor)
    , name_(config.getName())
{
    calTemp_ = config
                   .getFloatOr("calibration_temp", 0., std::nullopt,
                               std::nullopt, std::nullopt, std::nullopt,
                               false)
                   .value_or(0.);
    maxValidTemp_ =
        config.getFloatOr("max_validation_temp", 60.).value_or(60.);
    dcMinTemp_ =
        config.getFloatOr("drift_calibration_min_temp", 0.).value_or(0.);
    // Upstream config.getlists('drift_calibration', seps=(',', '\n'),
    // parser=float)
    const auto dc = config.getLists("drift_calibration", {",", "\n"},
                                    std::nullopt, false);
    if (!dc.empty()) {
        for (const auto& coefs : dc) {
            if (coefs.size() != 3)
                throw ConfigError(
                    "Invalid polynomial in drift calibration");
        }
        for (const auto& coefs : dc) {
            std::vector<double> vals;
            vals.reserve(3);
            for (const auto& s : coefs)
                vals.push_back(std::stod(s));
            driftCalibration_.push_back(
                Polynomial2d{vals[0], vals[1], vals[2]});
        }
        checkCalibration(driftCalibration_, dcMinTemp_, maxValidTemp_);
        const auto& lowPoly = driftCalibration_.back();
        for (int t = 0; t <= 120; ++t)
            minFreq_ = std::min(minFreq_, lowPoly(static_cast<double>(t)));
        std::string calStr;
        for (size_t i = 0; i < driftCalibration_.size(); ++i) {
            if (i)
                calStr += '\n';
            calStr += std::format("{:.6f}, {:.6f}, {:.6f}",
                                  driftCalibration_[i].a,
                                  driftCalibration_[i].b,
                                  driftCalibration_[i].c);
        }
        printer_->log(std::format(
            "{}: loaded temperature drift calibration. Min Temp: {:.2f},"
            " Min Freq: {:.6f}\n{}",
            name_, dcMinTemp_, minFreq_, calStr));
    } else {
        printer_->log(std::format(
            "{}: No drift calibration configured, disabling temperature "
            "drift compensation",
            name_));
    }
    enabled_ = !driftCalibration_.empty();
    if (calTemp_ < 1e-6 && enabled_) {
        enabled_ = false;
        printer_->log(std::format(
            "{}: No temperature saved for eddy probe calibration, "
            "disabling temperature drift compensation.",
            name_));
    }
}

void ProbeDriftCompensation::setEnabled(GcodeCommand& gcmd)
{
    const int64_t enabled = gcmd.getInt("ENABLE");
    if (enabled) {
        if (driftCalibration_.empty())
            throw CommandError(
                "No drift calibration configured, cannot enable "
                "temperature drift compensation");
        if (calTemp_ < 1e-6)
            throw CommandError(
                "Z Calibration temperature not configured, cannot enable "
                "temperature drift compensation");
    }
    enabled_ = enabled != 0;
}

double ProbeDriftCompensation::getTemperature()
{
    return sensor_->getTemp(0.).first;
}

void ProbeDriftCompensation::noteZCalibrationStart()
{
    calTemp_ = getTemperature();
}

void ProbeDriftCompensation::noteZCalibrationFinish()
{
    calTemp_ = (calTemp_ + getTemperature()) / 2.0;
    if (auto* configFile = printer_->configObject().get())
        configFile->set(name_, "calibration_temp",
                        std::format("{:.6f} ", calTemp_));
    if (auto* gcode = printer_->lookupObject("gcode", nullptr).get()) {
        auto* gd = dynamic_cast<GcodeDispatch*>(gcode);
        if (gd)
            gd->respondInfo(
                std::format("{}: Z Calibration Temperature set to {:.2f}. "
                            "The SAVE_CONFIG command will update the "
                            "printer config file and restart the printer.",
                            name_, calTemp_));
    }
}

void ProbeDriftCompensation::startCalibration()
{
    enabled_ = false;
    calibrationSamples_.emplace();
    calibrationSamples_->resize(kDriftSampleCount);
}

void ProbeDriftCompensation::checkCalibration(
    const std::vector<Polynomial2d>& calibration, double startTemp,
    double endTemp)
{
    const int start = static_cast<int>(startTemp);
    const int end = static_cast<int>(endTemp) + 1;
    for (int temp = start; temp < end; ++temp) {
        double lastFreq = calibration.front()(static_cast<double>(temp));
        for (size_t i = 1; i < calibration.size(); ++i) {
            const double nextFreq =
                calibration[i](static_cast<double>(temp));
            if (nextFreq >= lastFreq)
                throw CommandError(
                    std::format("{}: invalid calibration detected, curve "
                                "at index {} overlaps previous curve at "
                                "temp {}C.",
                                name_, i + 1, temp));
            lastFreq = nextFreq;
        }
    }
}

void ProbeDriftCompensation::finishCalibration(bool success)
{
    auto calSamples = std::move(calibrationSamples_);
    calibrationSamples_.reset();
    if (!success)
        return;
    auto* gcodeObj = printer_->lookupObject("gcode", nullptr).get();
    auto* gcode = dynamic_cast<GcodeDispatch*>(gcodeObj);
    if (!gcode)
        return;
    if (calSamples->size() < 3)
        throw CommandError("calibration error, not enough samples");
    const double minTemp = (*calSamples)[0].empty()
                                ? 0.
                                : (*calSamples)[0].front().first;
    const double maxTemp = (*calSamples).back().empty()
                               ? 0.
                               : (*calSamples).back().back().first;
    std::vector<Polynomial2d> polynomials;
    polynomials.reserve(calSamples->size());
    for (size_t i = 0; i < calSamples->size(); ++i) {
        const double height = .05 + static_cast<double>(i) * .5;
        Polynomial2d poly = Polynomial2d::fit((*calSamples)[i]);
        polynomials.push_back(poly);
        printer_->log(std::format("Polynomial at Z={:.2f}: ({:.6f}, "
                                  "{:.6f}, {:.6f})",
                                  height, poly.a, poly.b, poly.c));
    }
    const double endVldTemp = std::max(maxValidTemp_, maxTemp);
    checkCalibration(polynomials, minTemp, endVldTemp);
    std::string coefCfg = "\n";
    for (size_t i = 0; i < polynomials.size(); ++i) {
        if (i)
            coefCfg += '\n';
        coefCfg += std::format("{:.6f}, {:.6f}, {:.6f}",
                               polynomials[i].a, polynomials[i].b,
                               polynomials[i].c);
    }
    if (auto* configFile = printer_->configObject().get()) {
        configFile->set(name_, "drift_calibration", coefCfg);
        configFile->set(name_, "drift_calibration_min_temp",
                        std::format("{:.6f}", minTemp));
    }
    gcode->respondInfo(
        std::format("{}: generated {} 2D polynomials\n"
                    "The SAVE_CONFIG command will update the printer "
                    "config file and restart the printer.",
                    name_, polynomials.size()));
}

Task<double> ProbeDriftCompensation::collectSample(
    const ProbeResult& mpresult, double toolZeroZ,
    const std::array<double, 3>& speeds)
{
    ToolHead* toolhead = nullptr;
    {
        auto thObj = printer_->lookupObject("toolhead", nullptr);
        toolhead = thObj
                       ? dynamic_cast<ToolHead*>(thObj.get())
                       : nullptr;
    }
    if (!toolhead)
        throw CommandError("toolhead not available");
    const double liftSpeed = speeds[0], probeSpeed = speeds[1];
    Coord curPos = toolhead->getPosition();
    if (curPos.size() < 3)
        curPos.resize(3, 0.);

    // Shared state between the coroutine and the sensor client callback.
    struct CollectState {
        std::deque<std::tuple<int, double, double>> moveTimes;
        std::vector<double> temps;
        std::vector<std::vector<DriftSampleMsg>> probeSamples;
        bool finished = false;
    };
    auto state = std::make_shared<CollectState>();
    state->temps.assign(kDriftSampleCount, 0.);
    state->probeSamples.resize(kDriftSampleCount);

    // Upstream sect_name lookup + add_client.
    const std::string sectName =
        "probe_eddy_current " + sensor_->pname();
    auto probeObj = printer_->lookupObject(sectName, nullptr);
    auto* driftProbe =
        probeObj ? dynamic_cast<IEddyDriftProbe*>(probeObj.get()) : nullptr;
    if (!driftProbe)
        throw CommandError(
            std::format("probe object {} not available", sectName));
    driftProbe->addClient(
        [state, this](const StatusMap& msg) -> bool {
            if (state->finished)
                return false;
            if (!state->moveTimes.empty()) {
                auto [idx, startTime, endTime] = state->moveTimes.front();
                const double curTemp = getTemperature();
                for (const auto& sample : driftExtractMsg(msg)) {
                    double ptime = sample.time;
                    while (ptime > endTime) {
                        state->moveTimes.pop_front();
                        if (state->moveTimes.empty())
                            return idx >=
                                   static_cast<int>(kDriftSampleCount) -
                                       1;
                        std::tie(idx, startTime, endTime) =
                            state->moveTimes.front();
                    }
                    if (ptime < startTime)
                        continue;
                    state->temps[idx] = curTemp;
                    state->probeSamples[idx].push_back(sample);
                }
            }
            return true;
        });

    auto toMove = [](const Coord& pos) {
        std::vector<std::optional<double>> out;
        out.reserve(3);
        for (size_t i = 0; i < 3; ++i)
            out.push_back(i < pos.size() ? std::optional<double>(pos[i])
                                         : std::optional<double>(0.));
        return out;
    };

    for (size_t i = 0; i < kDriftSampleCount; ++i) {
        if (i == 0) {
            // Move down to first sample location
            curPos[2] = toolZeroZ + .05;
        } else {
            // Sample each .5mm in z
            curPos[2] += 1.;
            toolhead->manualMove(toMove(curPos), liftSpeed);
            curPos[2] -= .5;
        }
        toolhead->manualMove(toMove(curPos), probeSpeed);
        const double start = toolhead->getLastMoveTime() + .05;
        const double end = start + .1;
        state->moveTimes.emplace_back(
            static_cast<int>(i), start, end);
        toolhead->dwell(.2);
    }
    co_await toolhead->waitMovesTask();
    // Wait for sample collection to finish (upstream reactor.pause loop)
    auto& reactor = printer_->reactor();
    while (!state->moveTimes.empty())
        co_await reactorSleep(reactor, .1);
    state->finished = true;

    double sampleTemp = 0.;
    for (double t : state->temps)
        sampleTemp += t;
    sampleTemp /= static_cast<double>(state->temps.size());
    for (size_t i = 0; i < state->probeSamples.size(); ++i) {
        const auto& data = state->probeSamples[i];
        if (data.empty())
            continue;
        double freqSum = 0., zSum = 0.;
        for (const auto& d : data) {
            freqSum += d.freq;
            zSum += d.z;
        }
        const double avgFreq = freqSum / data.size();
        const double avgZ = zSum / data.size();
        const double kinZ =
            static_cast<double>(i) * .5 + .05 + mpresult.bedZ;
        printer_->log(std::format(
            "Probe Values at Temp {:.2f}C, Z {:.4f}mm: Avg Freq = {:.6f},"
            " Avg Measured Z = {:.6f}",
            sampleTemp, kinZ, avgFreq, avgZ));
        if (calibrationSamples_)
            (*calibrationSamples_)[i].emplace_back(sampleTemp, avgFreq);
    }
    co_return sampleTemp;
}

double ProbeDriftCompensation::calcFreq(double freq, double originTemp,
                                        double destTemp) const
{
    // Upstream _calc_freq.
    std::optional<double> highFreq, lowFreq;
    for (size_t pos = 0; pos < driftCalibration_.size(); ++pos) {
        const auto& poly = driftCalibration_[pos];
        highFreq = lowFreq;
        lowFreq = poly(originTemp);
        if (freq >= *lowFreq) {
            if (!highFreq.has_value()) {
                // Frequency above max calibration value
                const double err = poly(destTemp) - *lowFreq;
                return freq + err;
            }
            const double t = std::min(
                1., std::max(0., (freq - *lowFreq) /
                                    (*highFreq - *lowFreq)));
            const double lowTgtFreq = poly(destTemp);
            const double highTgtFreq =
                driftCalibration_[pos - 1](destTemp);
            return (1 - t) * lowTgtFreq + t * highTgtFreq;
        }
    }
    // Frequency below minimum, no correction
    return freq;
}

double ProbeDriftCompensation::adjustFreq(double freq, double originTemp)
{
    // Upstream adjust_freq(freq, origin_temp=None): callers pass the
    // current sensor temperature (same value as get_temperature()).
    if (!enabled_ || freq < minFreq_)
        return freq;
    return calcFreq(freq, originTemp, calTemp_);
}

double ProbeDriftCompensation::unadjustFreq(double freq)
{
    // Upstream unadjust_freq(freq, dest_temp=None).
    if (!enabled_ || freq < minFreq_)
        return freq;
    return calcFreq(freq, calTemp_, getTemperature());
}

// ---------------------------------------------------------------------------
// TemperatureProbe — upstream TemperatureProbe
// ---------------------------------------------------------------------------

TemperatureProbe::TemperatureProbe(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , name_(config.getName())
    , pname_(secondWord(config.getName()))
{
    gcode_ = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode_)
        throw ConfigError("gcode object not available");
    toolhead_ = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead", nullptr).get());

    // Upstream config.getfloat("speed", None, above=0.)
    speed_ = config.getFloatOr("speed", std::nullopt, std::nullopt,
                               std::nullopt, 0.);
    horizontalMoveZ_ =
        config.getFloatOr("horizontal_move_z", 2., std::nullopt,
                          std::nullopt, 0.)
            .value_or(2.);
    restingZ_ = config
                    .getFloatOr("resting_z", .4, std::nullopt,
                                std::nullopt, 0.)
                    .value_or(.4);
    if (auto pos = config.getFloatListOr("calibration_position",
                                         std::nullopt, ",", 3))
        calPos_ = std::array<double, 3>{(*pos)[0], (*pos)[1], (*pos)[2]};
    calBedTemp_ = config.getFloatOr("calibration_bed_temp", std::nullopt,
                                    50.);
    calExtruderTemp_ =
        config.getFloatOr("calibration_extruder_temp", std::nullopt,
                          50.);
    calExtruderZ_ =
        config.getFloatOr("extruder_heating_z", 50., std::nullopt,
                          std::nullopt, 0.)
            .value_or(50.);
    // Setup temperature sensor
    const double smoothTime =
        config.getFloatOr("smooth_time", 2., std::nullopt,
                          std::nullopt, 0.)
            .value_or(2.);
    invSmoothTime_ = 1. / smoothTime;
    minTemp_ = config
                   .getFloatOr("min_temp", kKelvinToCelsius,
                               kKelvinToCelsius)
                   .value_or(kKelvinToCelsius);
    maxTemp_ =
        config.getFloatOr("max_temp", 99999999.9, std::nullopt,
                          minTemp_)
            .value_or(99999999.9);
    auto pheatersObj = printer_->loadObject(config, "heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(pheatersObj.get());
    if (!pheaters)
        throw ConfigError("heaters object not available");
    sensor_ = pheaters->setupSensor(config);
    sensor_->setupMinMax(minTemp_, maxTemp_);
    sensor_->setupCallback(
        [this](double readTime, double temp) {
            tempCallback(readTime, temp);
        });
    pheaters->registerSensor(config, this);

    // Register GCode commands — CALIBRATE is async because the tap
    // method co_awaits the probe session like upstream's blocking
    // _auto_probe on the gcode thread.
    gcode_->registerAsyncMuxCommand(
        "TEMPERATURE_PROBE_CALIBRATE", "PROBE", pname_,
        [this](GcodeCommand& g) { return cmdTemperatureProbeCalibrate(g); },
        "Calibrate probe temperature drift compensation");
    gcode_->registerMuxCommand(
        "TEMPERATURE_PROBE_ENABLE", "PROBE", pname_,
        [this](GcodeCommand& g) { cmdTemperatureProbeEnable(g); },
        "Set adjustment factor applied to drift correction");

    // Register Drift Compensation Helper with probe
    const std::string fullProbeName =
        "probe_eddy_current " + pname_;
    if (config.hasSection(fullProbeName)) {
        auto pprobe = printer_->loadObject(config, fullProbeName);
        auto* driftProbe =
            pprobe ? dynamic_cast<IEddyDriftProbe*>(pprobe.get()) : nullptr;
        if (driftProbe) {
            calHelper_ = std::make_shared<ProbeDriftCompensation>(
                config, *this);
            driftProbe->registerDriftCompensation(calHelper_);
            printer_->log(std::format(
                "{}: registered drift compensation with probe [{}]",
                name_, fullProbeName));
        } else {
            printer_->log(std::format(
                "{}: probe [{}] does not support drift compensation",
                name_, fullProbeName));
        }
    } else {
        printer_->log(std::format(
            "{}: No probe named {} configured, thermal drift compensation "
            "disabled.",
            name_, pname_));
    }
}

void TemperatureProbe::tempCallback(double readTime, double temp)
{
    double& smoothed = lastMeasurement_[0];
    const double timeDiff = readTime - lastTempReadTime_;
    lastTempReadTime_ = readTime;
    const double tempDiff = temp - smoothed;
    const double adjTime = std::min(timeDiff * invSmoothTime_, 1.);
    smoothed += tempDiff * adjTime;
    lastMeasurement_[1] = std::min(lastMeasurement_[1], smoothed);
    lastMeasurement_[2] = std::max(lastMeasurement_[2], smoothed);
    if (inCalibration_ && smoothed >= nextAutoTemp_) {
        printer_->reactor().registerAsyncCallback(
            [this](double eventtime) { checkKickNext(eventtime); });
    }
}

void TemperatureProbe::checkKickNext(double /*eventtime*/)
{
    const double smoothedTemp = lastMeasurement_[0];
    if (inCalibration_ && smoothedTemp >= nextAutoTemp_) {
        nextAutoTemp_ = kMaxAutoTemp;
        if (gcode_) {
            auto task = gcode_->runScript("TEMPERATURE_PROBE_NEXT");
            task.detach();
        }
    }
}

std::pair<double, double> TemperatureProbe::getTemp(double /*eventtime*/)
{
    return {lastMeasurement_[0], targetTemp_};
}

StatusMap TemperatureProbe::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["temperature"] =
        statusDouble(std::round(lastMeasurement_[0] * 100.) / 100.);
    res.items["measured_min_temp"] =
        statusDouble(std::round(lastMeasurement_[1] * 100.) / 100.);
    res.items["measured_max_temp"] =
        statusDouble(std::round(lastMeasurement_[2] * 100.) / 100.);
    res.items["in_calibration"] = statusBool(inCalibration_);
    res.items["estimated_expansion"] =
        statusDouble(totalExpansion_);
    res.items["compensation_enabled"] =
        statusBool(calHelper_ && calHelper_->isEnabled());
    return res;
}

std::pair<bool, std::string> TemperatureProbe::stats(double /*eventtime*/)
{
    return {false,
            std::format("{}: temp={:.1f}", name_, lastMeasurement_[0])};
}

PrinterProbe* TemperatureProbe::getProbe()
{
    auto probeObj = printer_->lookupObject("probe", nullptr);
    return probeObj ? dynamic_cast<PrinterProbe*>(probeObj.get())
                    : nullptr;
}

std::array<double, 3> TemperatureProbe::getSpeeds(
    const GcodeCommand* gcmd)
{
    // Upstream _get_speeds: pparams from probe.get_probe_params().
    PrinterProbe* probe = getProbe();
    if (!probe)
        throw CommandError("No probe configured");
    const ProbeParams pparams = probe->getProbeParams(gcmd);
    const double probeSpeed = pparams.probeSpeed;
    const double liftSpeed = pparams.liftSpeed;
    const double moveSpeed =
        speed_.value_or(std::max(probeSpeed, liftSpeed));
    return {liftSpeed, probeSpeed, moveSpeed};
}

void TemperatureProbe::checkHomed()
{
    if (!toolhead_)
        throw CommandError("toolhead not available");
    const StatusMap status = toolhead_->getStatus(0.);
    auto it = status.items.find("homed_axes");
    std::string homed;
    if (it != status.items.end()) {
        if (const auto* s = std::get_if<std::string>(&it->second.data))
            homed = *s;
    }
    for (char axis : {'x', 'y', 'z'})
        if (homed.find(axis) == std::string::npos)
            throw CommandError(
                "Printer must be homed before calibration");
}

void TemperatureProbe::setExtruderTemp(double temp, bool wait)
{
    if (!calExtruderTemp_.has_value())
        // Extruder temperature not configured
        return;
    ExtraAxisHandler* extruder = toolhead_ ? toolhead_->getExtruder()
                                          : nullptr;
    if (!extruder)
        return;
    const std::string& extrName = extruder->getName();
    gcode_->runScriptFromCommand(
        std::format("SET_HEATER_TEMPERATURE HEATER={} TARGET={:.6f}",
                    extrName, temp));
    if (wait)
        gcode_->runScriptFromCommand(
            std::format("TEMPERATURE_WAIT SENSOR={} MINIMUM={:.6f}",
                        extrName, temp));
}

void TemperatureProbe::setBedTemp(double temp)
{
    if (!calBedTemp_.has_value())
        // Bed temperature not configured
        return;
    gcode_->runScriptFromCommand(
        std::format("SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET={:.6f}",
                    temp));
}

void TemperatureProbe::moveToStart()
{
    Coord curPos = toolhead_->getPosition();
    if (curPos.size() < 3)
        curPos.resize(3, 0.);
    const auto speeds = getSpeeds();
    const double moveSpeed = speeds[2];
    auto toMove = [](const Coord& pos) {
        std::vector<std::optional<double>> out;
        out.reserve(3);
        for (size_t i = 0; i < 3; ++i)
            out.push_back(i < pos.size()
                              ? std::optional<double>(pos[i])
                              : std::optional<double>(0.));
        return out;
    };
    if (calPos_.has_value()) {
        if (calExtruderTemp_.has_value()) {
            // Move to extruder heating z position
            curPos[2] = calExtruderZ_;
            toolhead_->manualMove(toMove(curPos), moveSpeed);
        }
        toolhead_->manualMove(
            {std::optional<double>((*calPos_)[0]),
             std::optional<double>((*calPos_)[1]),
             std::nullopt},
            moveSpeed);
        setExtruderTemp(*calExtruderTemp_, true);
        toolhead_->manualMove(
            {std::optional<double>((*calPos_)[0]),
             std::optional<double>((*calPos_)[1]),
             std::optional<double>((*calPos_)[2])},
            moveSpeed);
    } else if (calExtruderTemp_.has_value()) {
        curPos[2] = calExtruderZ_;
        toolhead_->manualMove(toMove(curPos), moveSpeed);
        setExtruderTemp(*calExtruderTemp_, true);
    }
}

void TemperatureProbe::finalizeDriftCal(
    bool success, const std::optional<std::string>& msg)
{
    nextAutoTemp_ = kMaxAutoTemp;
    targetTemp_ = 0.;
    expectedCount_ = 0;
    sampleCount_ = 0;
    step_ = 2.;
    inCalibration_ = false;
    lastZeroPos_.reset();
    totalExpansion_ = 0.;
    startPos_ = {0., 0., 0.};
    // Unregister Temporary Commands
    gcode_->registerCommand("ABORT", nullptr);
    gcode_->registerCommand("TEMPERATURE_PROBE_NEXT", nullptr);
    gcode_->registerCommand("TEMPERATURE_PROBE_COMPLETE", nullptr);
    // Turn off heaters
    setExtruderTemp(0.);
    setBedTemp(0.);
    // Upstream: finish_calibration's gcode.error replaces msg; then
    // msg = msg or "calibration aborted".
    bool finalSuccess = success;
    std::optional<std::string> finalMsg = msg;
    if (calHelper_) {
        try
        {
            calHelper_->finishCalibration(success);
        }
        catch (const CommandError& e)
        {
            finalSuccess = false;
            finalMsg = e.what();
        }
    }
    if (!finalSuccess) {
        if (!finalMsg.has_value())
            finalMsg = std::format("{}: calibration aborted", name_);
        gcode_->respondInfo(*finalMsg);
    }
}

Task<void> TemperatureProbe::collectAndFinalize(
    const ProbeResult& mpresult, double toolZeroZ)
{
    double lastTemp = 0.;
    try
    {
        // Upstream _collect_sample: lift/move over the probe offset,
        // then cal_helper.collect_sample.
        const auto speeds = getSpeeds();
        const double liftSpeed = speeds[0], moveSpeed = speeds[2];
        Coord curPos = toolhead_->getPosition();
        if (curPos.size() < 3)
            curPos.resize(3, 0.);
        curPos[2] += horizontalMoveZ_;
        toolhead_->manualMove(
            {std::optional<double>(curPos[0]),
             std::optional<double>(curPos[1]),
             std::optional<double>(curPos[2])},
            liftSpeed);
        PrinterProbe* probe = getProbe();
        const auto offsets = probe ? probe->getOffsets()
                                   : std::array<double, 3>{0., 0., 0.};
        curPos[0] -= offsets[0];
        curPos[1] -= offsets[1];
        toolhead_->manualMove(
            {std::optional<double>(curPos[0]),
             std::optional<double>(curPos[1]),
             std::optional<double>(curPos[2])},
            moveSpeed);
        lastTemp = co_await calHelper_->collectSample(mpresult,
                                                      toolZeroZ, speeds);
    }
    catch (...)
    {
        finalizeDriftCal(false);
        throw;
    }
    sampleCount_ += 1;
    if (lastTemp >= targetTemp_) {
        // Calibration Done
        finalizeDriftCal(true);
        co_return;
    }
    // Upstream _prepare_next_sample.
    gcode_->registerCommand(
        "ABORT",
        [this](GcodeCommand& g) { cmdTemperatureProbeAbort(g); },
        false, "Abort Probe Drift Calibration");
    const double probeSpeed = getSpeeds()[1];
    Coord curPos = toolhead_->getPosition();
    if (curPos.size() < 3)
        curPos.resize(3, 0.);
    curPos[2] = toolZeroZ + restingZ_;
    toolhead_->manualMove(
        {std::optional<double>(curPos[0]),
         std::optional<double>(curPos[1]),
         std::optional<double>(curPos[2])},
        probeSpeed);
    nextAutoTemp_ = lastTemp + step_;
    gcode_->respondInfo(
        std::format("{}: collected sample {}/{} at temp {:.2f}C, next "
                    "sample scheduled at temp {:.2f}C",
                    name_, sampleCount_, expectedCount_, lastTemp,
                    nextAutoTemp_));
    try
    {
        if (sampleCount_ == 1)
            setBedTemp(*calBedTemp_);
    }
    catch (...)
    {
        finalizeDriftCal(false);
        throw;
    }
    co_return;
}

Task<void> TemperatureProbe::autoProbeTask(GcodeCommand& gcmd)
{
    // Upstream _auto_probe: PROBE METHOD=<method> via a probe session.
    ParamMap foParams = gcmd.params();
    foParams.set("METHOD", method_);
    auto foGcmd =
        gcode_->createGcodeCommand("PROBE", "PROBE", foParams);
    PrinterProbe* probe = getProbe();
    if (!probe)
        throw CommandError("No probe configured");
    SampleAveragingHelper& session = probe->startProbeSession(*foGcmd);
    co_await session.runProbe(foGcmd);
    const auto positions = session.pullProbedResults();
    session.endProbeSession();
    if (positions.empty())
        throw CommandError("Tap probing returned no results");
    const ProbeResult& pos = positions.front();
    // Same tail as _manual_probe_finalize.
    if (lastZeroPos_.has_value()) {
        const double zDiff = *lastZeroPos_ - pos.bedZ;
        totalExpansion_ += zDiff;
        printer_->log(std::format(
            "Estimated Total Thermal Expansion: {:.6f}",
            totalExpansion_));
    }
    lastZeroPos_ = pos.bedZ;
    const double toolZeroZ = toolhead_->getPosition()[2];
    co_await collectAndFinalize(pos, toolZeroZ);
}

/// Shared tail of cmd_TEMPERATURE_PROBE_CALIBRATE /
/// cmd_TEMPERATURE_PROBE_NEXT (upstream duplicated bodies).
void TemperatureProbe::startManualProbe(GcodeCommand& gcmd)
{
    auto durable = gcode_->createGcodeCommand(
        gcmd.command(), gcmd.commandLine(), gcmd.params());
    auto finalizeCb =
        [this](const std::optional<ProbeResult>& mpresult) {
            if (!mpresult.has_value()) {
                // Calibration aborted
                finalizeDriftCal(false);
                return;
            }
            if (lastZeroPos_.has_value()) {
                const double zDiff = *lastZeroPos_ - mpresult->bedZ;
                totalExpansion_ += zDiff;
                printer_->log(std::format(
                    "Estimated Total Thermal Expansion: {:.6f}",
                    totalExpansion_));
            }
            lastZeroPos_ = mpresult->bedZ;
            const double toolZeroZ = toolhead_->getPosition()[2];
            // Upstream calls _collect_sample synchronously; the
            // coroutine form is driven to completion by the reactor.
            finalizeTask_ = runDetached(
                *printer_,
                collectAndFinalize(*mpresult, toolZeroZ));
        };
    ManualProbeHelper::create(*printer_, durable, finalizeCb);
}

Task<void> TemperatureProbe::cmdTemperatureProbeCalibrate(
    GcodeCommand& gcmd)
{
    method_ = gcmd.get("METHOD", "manual");
    for (char& c : method_)
        c = static_cast<char>(std::tolower(
            static_cast<unsigned char>(c)));
    if (!calHelper_)
        throw CommandError(std::format(
            "No calibration helper registered for [{}]", name_));
    checkHomed();
    PrinterProbe* probe = getProbe();
    if (!probe)
        throw CommandError("No probe configured");
    const auto probeStatus = probe->getStatus(0.);
    std::string probeName;
    if (auto it = probeStatus.items.find("name");
        it != probeStatus.items.end())
        if (const auto* s = std::get_if<std::string>(&it->second.data))
            probeName = *s;
    const std::string shortName = lastWord(probeName);
    if (shortName != pname_)
        throw CommandError(std::format(
            "[{}] not linked to registered probe [{}].", name_,
            probeName));
    verifyNoManualProbe(*printer_);
    if (inCalibration_)
        throw CommandError(
            "Already in probe drift calibration. Use "
            "TEMPERATURE_PROBE_COMPLETE or ABORT to exit.");
    const double curTemp = lastMeasurement_[0];
    const double targetTemp =
        gcmd.getFloat("TARGET", curTemp, std::nullopt, std::nullopt,
                      curTemp);
    const double step = gcmd.getFloat("STEP", 2., 1.);
    const int expectedCount = static_cast<int>(
        (targetTemp - curTemp) / step + .5);
    if (expectedCount < 3)
        throw CommandError(std::format(
            "Invalid STEP and/or TARGET parameters resulted in too few "
            "expected samples: {}",
            expectedCount));
    try
    {
        gcode_->registerAsyncCommand(
            "TEMPERATURE_PROBE_NEXT",
            [this](GcodeCommand& g) { return cmdTemperatureProbeNext(g); },
            false, "Sample next probe drift temperature");
        gcode_->registerCommand(
            "TEMPERATURE_PROBE_COMPLETE",
            [this](GcodeCommand& g) { cmdTemperatureProbeComplete(g); },
            false, "Sample next probe drift temperature");
    }
    catch (const ConfigError&)
    {
        throw CommandError(
            "Auxiliary Probe Drift Commands already registered. Use "
            "TEMPERATURE_PROBE_COMPLETE or ABORT to exit.");
    }
    inCalibration_ = true;
    calHelper_->startCalibration();
    targetTemp_ = targetTemp;
    step_ = step;
    sampleCount_ = 0;
    expectedCount_ = expectedCount;
    // If configured move to heating position and turn on extruder
    try
    {
        moveToStart();
    }
    catch (const CommandError&)
    {
        finalizeDriftCal(false, "Error during initial move");
        throw;
    }
    // Capture start position and begin initial probe
    const Coord pos = toolhead_->getPosition();
    startPos_ = {pos.size() > 0 ? pos[0] : 0.,
                 pos.size() > 1 ? pos[1] : 0., 0.};
    if (method_ == "tap") {
        co_await autoProbeTask(gcmd);
        co_return;
    }
    startManualProbe(gcmd);
    co_return;
}

Task<void> TemperatureProbe::cmdTemperatureProbeNext(GcodeCommand& gcmd)
{
    verifyNoManualProbe(*printer_);
    nextAutoTemp_ = kMaxAutoTemp;
    // Lift and Move to nozzle back to start position
    Coord curpos = toolhead_->getPosition();
    if (curpos.size() < 3)
        curpos.resize(3, 0.);
    const double startZ = curpos[2];
    const auto speeds = getSpeeds(&gcmd);
    const double liftSpeed = speeds[0], probeSpeed = speeds[1],
                 moveSpeed = speeds[2];
    // Move nozzle to the manual probing position
    curpos[2] += horizontalMoveZ_;
    toolhead_->manualMove(
        {std::optional<double>(curpos[0]),
         std::optional<double>(curpos[1]),
         std::optional<double>(curpos[2])},
        liftSpeed);
    curpos[0] = startPos_[0];
    curpos[1] = startPos_[1];
    toolhead_->manualMove(
        {std::optional<double>(curpos[0]),
         std::optional<double>(curpos[1]),
         std::optional<double>(curpos[2])},
        moveSpeed);
    curpos[2] = startZ;
    toolhead_->manualMove(
        {std::optional<double>(curpos[0]),
         std::optional<double>(curpos[1]),
         std::optional<double>(curpos[2])},
        probeSpeed);
    gcode_->registerCommand("ABORT", nullptr);
    if (method_ == "tap") {
        co_await autoProbeTask(gcmd);
        co_return;
    }
    startManualProbe(gcmd);
    co_return;
}

void TemperatureProbe::cmdTemperatureProbeComplete(GcodeCommand& /*gcmd*/)
{
    verifyNoManualProbe(*printer_);
    finalizeDriftCal(sampleCount_ >= 3);
}

void TemperatureProbe::cmdTemperatureProbeAbort(GcodeCommand& /*gcmd*/)
{
    finalizeDriftCal(false);
}

void TemperatureProbe::cmdTemperatureProbeEnable(GcodeCommand& gcmd)
{
    if (calHelper_)
        calHelper_->setEnabled(gcmd);
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerTemperatureProbeModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "temperature_probe", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<TemperatureProbe>(config);
        });
}

} // namespace tether::klipper::host
