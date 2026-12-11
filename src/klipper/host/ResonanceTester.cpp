// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file ResonanceTester.cpp
 * @brief Host port of klippy/extras/resonance_tester.py (pinned Klipper
 *        commit ce7002bedf37e938bb483572949f3703ac6476cb).
 */

#include "tether/klipper/host/ResonanceTester.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <format>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/InputShaper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

/// Look up a printer object and dynamic_cast; nullptr when absent.
template <typename T>
T* lookupObj(Printer& printer, const std::string& name)
{
    auto obj = printer.lookupObject(name, nullptr);
    return obj ? dynamic_cast<T*>(obj.get()) : nullptr;
}

/// Durable copy of a live gcode command for reactor Tasks
/// (same helper as AccelSensors.cpp).
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

/// Map async command failure onto the synchronous-dispatcher error path
/// (same mapping as AccelSensors.cpp's runGuardedAccel).
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& msg)
{
    printer.log(msg);
    gcode.respondInfo(msg, false);
    gcode.respondRaw("!! " + msg);
    printer.sendEvent("gcode:command_error");
}

std::string trim(const std::string& s)
{
    size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b])))
        ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
        --e;
    return s.substr(b, e - b);
}

std::string toLower(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(
            std::tolower(static_cast<unsigned char>(c)));
    return s;
}

/// status_double helper for StatusMap lookups (missing -> def).
double statusDouble(const StatusMap& map, const std::string& key,
                    double def = 0.)
{
    auto it = map.items.find(key);
    if (it == map.items.end())
        return def;
    if (const auto* d = std::get_if<double>(&it->second.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&it->second.data))
        return static_cast<double>(*i);
    return def;
}

const StatusMap* statusMap(const StatusValue& v)
{
    if (const auto* m = std::get_if<std::unique_ptr<StatusMap>>(&v.data))
        return m->get();
    return nullptr;
}

/// Python time.strftime("%Y%m%d_%H%M%S") default NAME.
std::string timestampName()
{
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return buf;
}

Coord makeMovePos(const std::array<double, 3>& xyz,
                  const std::vector<double>& tail)
{
    Coord pos;
    pos.reserve(3 + tail.size());
    pos.push_back(xyz[0]);
    pos.push_back(xyz[1]);
    pos.push_back(xyz[2]);
    pos.insert(pos.end(), tail.begin(), tail.end());
    return pos;
}

} // namespace

// ---------------------------------------------------------------------------
// TestAxis
// ---------------------------------------------------------------------------

TestAxis::TestAxis(std::string name) : name_(std::move(name))
{
    // Upstream indexes [(1,0,0),(0,1,0),(0,0,1)] by ord(axis)-ord('x').
    if (name_ == "x")
        vibDir_ = {1., 0., 0.};
    else if (name_ == "y")
        vibDir_ = {0., 1., 0.};
    else if (name_ == "z")
        vibDir_ = {0., 0., 1.};
    else
        vibDir_ = {1., 0., 0.}; // unreachable via parseAxis
}

TestAxis::TestAxis(std::array<double, 3> vibDir) : vibDir_(vibDir)
{
    double s = 0.;
    for (double d : vibDir_)
        s += d * d;
    s = std::sqrt(s);
    if (s > 0.)
        for (double& d : vibDir_)
            d /= s;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "axis=%.3f,%.3f,%.3f", vibDir_[0],
                  vibDir_[1], vibDir_[2]);
    name_ = buf;
}

bool TestAxis::matches(const std::string& chipAxis) const
{
    if (vibDir_[0] != 0. && chipAxis.find('x') != std::string::npos)
        return true;
    if (vibDir_[1] != 0. && chipAxis.find('y') != std::string::npos)
        return true;
    if (vibDir_[2] != 0. && chipAxis.find('z') != std::string::npos)
        return true;
    return false;
}

std::array<double, 3> TestAxis::getPoint(double l) const
{
    return {vibDir_[0] * l, vibDir_[1] * l, vibDir_[2] * l};
}

// ---------------------------------------------------------------------------
// VibrationPulseTestGenerator
// ---------------------------------------------------------------------------

VibrationPulseTestGenerator::VibrationPulseTestGenerator(
    ConfigWrapper& config)
{
    minFreq_ = config.getFloatOr("min_freq", 5., 1.).value_or(5.);
    maxFreq_ = config.getFloatOr("max_freq", 135., minFreq_, 300.)
                   .value_or(135.);
    maxFreqZ_ = config.getFloatOr("max_freq_z", 100., minFreq_, 300.)
                    .value_or(100.);
    accelPerHz_ = config.getFloatOr("accel_per_hz", 60., std::nullopt,
                                    std::nullopt, 0.)
                      .value_or(60.);
    accelPerHzZ_ = config.getFloatOr("accel_per_hz_z", 15., std::nullopt,
                                     std::nullopt, 0.)
                       .value_or(15.);
    hzPerSec_ = config.getFloatOr("hz_per_sec", 1., 0.1, 2.)
                    .value_or(1.);
}

void VibrationPulseTestGenerator::prepareTest(GcodeCommand& gcmd,
                                              bool isZ)
{
    freqStart_ = gcmd.getFloat("FREQ_START", minFreq_, 1.);
    freqEnd_ = gcmd.getFloat("FREQ_END", isZ ? maxFreqZ_ : maxFreq_,
                             freqStart_, 300.);
    testAccelPerHz_ =
        gcmd.getFloat("ACCEL_PER_HZ",
                      isZ ? accelPerHzZ_ : accelPerHz_, std::nullopt,
                      std::nullopt, 0.);
    testHzPerSec_ =
        gcmd.getFloat("HZ_PER_SEC", hzPerSec_, std::nullopt, 2., 0.);
}

std::vector<TestStep> VibrationPulseTestGenerator::genTest() const
{
    std::vector<TestStep> res;
    double freq = freqStart_;
    double sign = 1.;
    double time = 0.;
    while (freq <= freqEnd_ + 0.000001) {
        const double tSeg = .25 / freq;
        const double accel = testAccelPerHz_ * freq;
        time += tSeg;
        res.push_back({time, sign * accel, freq});
        time += tSeg;
        res.push_back({time, -sign * accel, freq});
        freq += 2. * tSeg * testHzPerSec_;
        sign = -sign;
    }
    return res;
}

// ---------------------------------------------------------------------------
// SweepingVibrationsTestGenerator
// ---------------------------------------------------------------------------

SweepingVibrationsTestGenerator::SweepingVibrationsTestGenerator(
    ConfigWrapper& config)
    : vibGen_(config)
{
    sweepingAccel_ = config.getFloatOr("sweeping_accel", 400.,
                                       std::nullopt, std::nullopt, 0.)
                         .value_or(400.);
    sweepingAccelZ_ = config.getFloatOr("sweeping_accel_z", 50.,
                                        std::nullopt, std::nullopt, 0.)
                          .value_or(50.);
    sweepingPeriod_ = config.getFloatOr("sweeping_period", 1.2, 0.)
                          .value_or(1.2);
}

void SweepingVibrationsTestGenerator::prepareTest(GcodeCommand& gcmd,
                                                  bool isZ)
{
    vibGen_.prepareTest(gcmd, isZ);
    testSweepingAccel_ =
        gcmd.getFloat("SWEEPING_ACCEL",
                      isZ ? sweepingAccelZ_ : sweepingAccel_,
                      std::nullopt, std::nullopt, 0.);
    testSweepingPeriod_ =
        gcmd.getFloat("SWEEPING_PERIOD", sweepingPeriod_, 0.);
}

std::vector<TestStep> SweepingVibrationsTestGenerator::genTest() const
{
    const auto testSeq = vibGen_.genTest();
    double accelFraction = std::sqrt(2.0) * 0.125;
    double tRem, sweepingAccel;
    if (testSweepingPeriod_ > 0.) {
        tRem = testSweepingPeriod_ * accelFraction;
        sweepingAccel = testSweepingAccel_;
    } else {
        tRem = std::numeric_limits<double>::infinity();
        sweepingAccel = 0.;
    }
    std::vector<TestStep> res;
    double lastT = 0.;
    double sig = 1.;
    accelFraction += 0.25;
    for (const auto& [nextT, accel, freq] : testSeq) {
        double tSeg = nextT - lastT;
        while (tRem <= tSeg) {
            lastT += tRem;
            res.push_back({lastT, accel + sweepingAccel * sig, freq});
            tSeg -= tRem;
            tRem = testSweepingPeriod_ * accelFraction;
            accelFraction = 0.5;
            sig = -sig;
        }
        tRem -= tSeg;
        res.push_back({nextT, accel + sweepingAccel * sig, freq});
        lastT = nextT;
    }
    return res;
}

/// Upstream lookup_z_limits (free helper; used by ResonanceTestExecutor).
std::pair<double, double> lookupZLimitsImpl(PrinterConfig& configfile);

// ---------------------------------------------------------------------------
// ResonanceTestExecutor
// ---------------------------------------------------------------------------

ResonanceTestExecutor::ResonanceTestExecutor(Printer* printer)
    : printer_(printer)
{
    gcode_ = lookupObj<GcodeDispatch>(*printer, "gcode");
}

Task<void> ResonanceTestExecutor::runTest(
    const std::vector<TestStep>& testSeq, const TestAxis& axis,
    const std::shared_ptr<GcodeCommand>& gcmd, bool inputShaping)
{
    if (!gcode_)
        throw CommandError("gcode object not available");
    ToolHead* toolhead = lookupObj<ToolHead>(*printer_, "toolhead");
    if (!toolhead)
        throw CommandError("toolhead object not available");
    PrinterConfig* configfile =
        lookupObj<PrinterConfig>(*printer_, "configfile");
    const Coord tpos = toolhead->getPosition();
    if (tpos.size() < 3)
        throw CommandError("Internal error reading toolhead position");
    double X = tpos[0], Y = tpos[1], Z = tpos[2];
    std::vector<double> tail(tpos.begin() + 3, tpos.end());

    // Upstream overrides maximum acceleration/velocity from the test seq.
    const double systime = printer_->reactor().monotonic();
    const StatusMap toolheadInfo = toolhead->getStatus(systime);
    const double oldMaxVelocity = statusDouble(toolheadInfo, "max_velocity");
    const double oldMaxAccel = statusDouble(toolheadInfo, "max_accel");
    const double oldMinCruiseRatio =
        statusDouble(toolheadInfo, "minimum_cruise_ratio");
    double maxAccel = 0.;
    for (const auto& s : testSeq)
        maxAccel = std::max(maxAccel, std::fabs(s.accel));
    double maxVelocity = 0., lastV = 0., lastT = 0.;
    for (const auto& s : testSeq) {
        const double v = lastV + s.accel * (s.t - lastT);
        maxVelocity = std::max(maxVelocity, std::fabs(v));
        lastT = s.t;
        lastV = v;
    }
    if (axis.getDir()[2]) {
        if (!configfile)
            throw CommandError("configfile object not available");
        auto [maxZVelocity, maxZAccel] = lookupZLimitsImpl(*configfile);
        std::string errorMsg;
        char buf[160];
        if (maxVelocity > maxZVelocity) {
            std::snprintf(buf, sizeof(buf),
                          "Insufficient maximum Z velocity for these"
                          " test parameters, increase at least to %.0f"
                          " mm/s for the resonance test.",
                          maxVelocity + 0.5);
            errorMsg = buf;
        }
        if (maxAccel > maxZAccel) {
            if (!errorMsg.empty())
                errorMsg += "\n";
            std::snprintf(buf, sizeof(buf),
                          "Insufficient maximum Z acceleration for these"
                          " test parameters, increase at least to %.0f"
                          " mm/s^2 for the resonance test.",
                          maxAccel + 0.5);
            errorMsg += buf;
        }
        if (!errorMsg.empty())
            throw CommandError(errorMsg);
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "SET_VELOCITY_LIMIT VELOCITY=%.0f ACCEL=%.0f"
                  " MINIMUM_CRUISE_RATIO=0",
                  maxVelocity + 0.5, maxAccel + 0.5);
    gcode_->runScriptFromCommand(buf);

    InputShaper* inputShaper = lookupObj<InputShaper>(*printer_,
                                                      "input_shaper");
    if (inputShaper && !inputShaping) {
        inputShaper->disableShaping();
        gcmd->responder()->respondInfo(
            "Disabled [input_shaper] for resonance testing");
    } else {
        inputShaper = nullptr;
    }

    lastV = lastT = 0.;
    double lastFreq = 0.;
    for (const auto& s : testSeq) {
        const double nextT = s.t, accel = s.accel, freq = s.freq;
        const double tSeg = nextT - lastT;
        const double absLastV = std::fabs(lastV);
        const double lastV2 = lastV * lastV;
        double v, absV;
        double halfInvAccel = 0.;
        double d;
        if (std::fabs(accel) < 0.000001) {
            v = lastV;
            absV = absLastV;
            if (absV < 0.000001) {
                toolhead->dwell(tSeg);
                lastT = nextT;
                lastFreq = freq;
                continue;
            }
            d = v * tSeg;
        } else {
            toolhead->setMaxVelocities(std::nullopt, std::fabs(accel),
                                       std::nullopt, std::nullopt);
            v = lastV + accel * tSeg;
            absV = std::fabs(v);
            if (absV < 0.000001)
                v = absV = 0.;
            halfInvAccel = .5 / accel;
            d = (v * v - lastV2) * halfInvAccel;
        }
        const auto pt = axis.getPoint(d);
        const double nX = X + pt[0], nY = Y + pt[1], nZ = Z + pt[2];
        toolhead->limitNextJunctionSpeed(absLastV);
        if (v * lastV < 0) {
            // The move first goes to a complete stop, then changes direction.
            const double dDecel = -lastV2 * halfInvAccel;
            const auto dp = axis.getPoint(dDecel);
            toolhead->move(makeMovePos({X + dp[0], Y + dp[1], Z + dp[2]},
                                       tail),
                           absLastV);
            toolhead->move(makeMovePos({nX, nY, nZ}, tail), absV);
        } else {
            toolhead->move(makeMovePos({nX, nY, nZ}, tail),
                           std::max(absV, absLastV));
        }
        if (std::floor(freq) > std::floor(lastFreq)) {
            std::snprintf(buf, sizeof(buf), "Testing frequency %.0f Hz",
                          freq);
            gcmd->responder()->respondInfo(buf);
            co_await reactorSleep(printer_->reactor(), 0.01);
        }
        X = nX;
        Y = nY;
        Z = nZ;
        lastT = nextT;
        lastV = v;
        lastFreq = freq;
    }
    if (lastV != 0.) {
        // Decelerate to a stop, continuing in the direction of motion.
        const double dDecel = .5 * lastV * std::fabs(lastV) / oldMaxAccel;
        const auto dp = axis.getPoint(dDecel);
        toolhead->setMaxVelocities(std::nullopt, oldMaxAccel, std::nullopt,
                                   std::nullopt);
        toolhead->move(makeMovePos({X + dp[0], Y + dp[1], Z + dp[2]},
                                   tail),
                       std::fabs(lastV));
    }
    // Restore the original acceleration values.
    std::snprintf(buf, sizeof(buf),
                  "SET_VELOCITY_LIMIT VELOCITY=%.3f ACCEL=%.3f"
                  " MINIMUM_CRUISE_RATIO=%.3f",
                  oldMaxVelocity, oldMaxAccel, oldMinCruiseRatio);
    gcode_->runScriptFromCommand(buf);
    if (inputShaper) {
        inputShaper->enableShaping();
        gcmd->responder()->respondInfo("Re-enabled [input_shaper]");
    }
    co_return;
}

// ---------------------------------------------------------------------------
// ResonanceTester
// ---------------------------------------------------------------------------

ResonanceTester::ResonanceTester(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()),
      printer_(config.getPrinter()),
      generator_(config),
      executor_(printer_)
{
    moveSpeed_ = config.getFloatOr("move_speed", 50., std::nullopt,
                                   std::nullopt, 0.)
                     .value_or(50.);
    // Upstream accel chip selection.  accel_chip (branch 1) and
    // accel_chip_y (branch 2) are required options upstream.
    std::vector<std::pair<std::string, std::string>> chipNames;
    const auto accelChipX = config.getOr("accel_chip_x", std::nullopt);
    if (!accelChipX || accelChipX->empty()) {
        chipNames.emplace_back("xy", trim(config.get("accel_chip")));
        chipNames.emplace_back(
            "z",
            trim(config.getOr("accel_chip_z", std::string("")).value_or(
                "")));
    } else {
        chipNames.emplace_back("x", trim(*accelChipX));
        chipNames.emplace_back("y", trim(config.get("accel_chip_y")));
        chipNames.emplace_back(
            "z", trim(config.getOr("accel_chip_z", std::string("")).value_or(
                          "")));
    }
    // Group chips by name (upstream itertools.groupby on sorted names).
    std::stable_sort(chipNames.begin(), chipNames.end(),
                     [](const auto& a, const auto& b) {
                         return a.second < b.second;
                     });
    for (size_t i = 0; i < chipNames.size();) {
        size_t j = i;
        std::string axes;
        while (j < chipNames.size() && chipNames[j].second == chipNames[i].second) {
            axes += chipNames[j].first;
            ++j;
        }
        std::sort(axes.begin(), axes.end());
        // Upstream keeps empty chip names in the grouping; connect()
        // skips them.  Filtering here is equivalent.
        if (!chipNames[i].second.empty())
            chipNamePairs_.emplace_back(axes, chipNames[i].second);
        i = j;
    }
    maxSmoothing_ = config.getFloatOr("max_smoothing", std::nullopt,
                                      0.05);
    // probe_points: getlists seps=(',', '\n') parser=float count=3.
    for (const auto& row : config.getLists("probe_points", {",", "\n"},
                                         3)) {
        if (row.size() != 3)
            throw ConfigError("Invalid probe_points parameter");
        std::array<double, 3> pt{};
        for (int k = 0; k < 3; ++k) {
            try {
                // Upstream parser=float is strict.
                pt[k] = ConfigFile::parseFloat(row[k]);
            } catch (const std::exception&) {
                throw ConfigError("Invalid probe_points parameter");
            }
        }
        probePoints_.push_back(pt);
    }

    gcode_ = lookupObj<GcodeDispatch>(*printer_, "gcode");
    if (gcode_) {
        gcode_->registerCommand(
            "MEASURE_AXES_NOISE",
            [this](GcodeCommand& gcmd) { cmdMeasureAxesNoise(gcmd); },
            false, "Measures noise of all enabled accelerometer chips");
        gcode_->registerCommand(
            "TEST_RESONANCES",
            [this](GcodeCommand& gcmd) { cmdTestResonances(gcmd); },
            false, "Runs the resonance test for a specified axis");
        gcode_->registerCommand(
            "SHAPER_CALIBRATE",
            [this](GcodeCommand& gcmd) { cmdShaperCalibrate(gcmd); },
            false,
            "Similar to TEST_RESONANCES but suggest input shaper config");
    }
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) {
            connect();
            return statusNull();
        });
}

void ResonanceTester::connect()
{
    accelChips_.clear();
    for (const auto& [chipAxis, chipName] : chipNamePairs_) {
        auto obj = printer_->lookupObject(chipName);
        auto* chip = dynamic_cast<IAccelChip*>(obj.get());
        if (!chip)
            throw ConfigError("'" + chipName +
                              "' is not an accelerometer");
        accelChips_.emplace_back(chipAxis, std::move(obj));
    }
}

void ResonanceTester::schedule(Task<void> task)
{
    pendingTasks_.push_back(std::move(task));
}

Task<void> ResonanceTester::runGuarded(Task<void> task)
{
    try {
        co_await task;
    } catch (const CommandError& e) {
        reportAsyncCommandError(*printer_, *gcode_, e.what());
    } catch (const std::exception& e) {
        printer_->log(std::string("Internal error on async resonance "
                                  "tester command: ") +
                      e.what());
        printer_->invokeShutdown(
            "Internal error on async resonance tester command");
        reportAsyncCommandError(*printer_, *gcode_, e.what());
    }
    co_return;
}

// -- Command entry points (sync parse + schedule) ---------------------------

void ResonanceTester::cmdTestResonances(GcodeCommand& gcmd)
{
    schedule(runGuarded(testResonancesRun(durableGcmd(*gcode_, gcmd))));
}

void ResonanceTester::cmdShaperCalibrate(GcodeCommand& gcmd)
{
    schedule(runGuarded(shaperCalibrateRun(durableGcmd(*gcode_, gcmd))));
}

void ResonanceTester::cmdMeasureAxesNoise(GcodeCommand& gcmd)
{
    schedule(runGuarded(measureAxesNoiseRun(durableGcmd(*gcode_, gcmd))));
}

// -- Upstream cmd_TEST_RESONANCES -------------------------------------------

Task<void> ResonanceTester::testResonancesRun(
    std::shared_ptr<GcodeCommand> gcmd)
{
    auto axis = parseAxis(*gcmd, toLower(gcmd->get("AXIS")));
    if (!axis)
        throw CommandError("Internal error parsing AXIS parameter");
    // Upstream `if chips_str:` — empty string means no CHIPS.
    const std::string chipsStr = gcmd->get("CHIPS", std::string());
    std::vector<std::shared_ptr<PrinterObject>> accelChips;
    const bool hasChips = !chipsStr.empty();
    if (hasChips)
        accelChips = parseChips(*gcmd, chipsStr);

    std::optional<std::array<double, 3>> testPoint;
    const std::string pointStr = gcmd->get("POINT", std::string());
    if (!pointStr.empty()) {
        std::vector<std::string> coords;
        size_t pos = 0;
        while (true) {
            size_t comma = pointStr.find(',', pos);
            coords.push_back(trim(pointStr.substr(
                pos, comma == std::string::npos
                         ? std::string::npos
                         : comma - pos)));
            if (comma == std::string::npos)
                break;
            pos = comma + 1;
        }
        if (coords.size() != 3)
            throw CommandError(
                "Invalid POINT parameter, must be 'x,y,z'");
        std::array<double, 3> pt{};
        try {
            // Python float() strictness (see parseAxis).
            for (int i = 0; i < 3; ++i)
                pt[i] = ConfigFile::parseFloat(coords[i]);
        } catch (const std::exception&) {
            throw CommandError(
                "Invalid POINT parameter, must be 'x,y,z' where x, y "
                "and z are valid floating point numbers");
        }
        testPoint = pt;
    }

    std::string outputsStr = gcmd->get("OUTPUT", "resonances");
    std::vector<std::string> outputs;
    {
        size_t pos = 0;
        while (true) {
            size_t comma = outputsStr.find(',', pos);
            outputs.push_back(toLower(outputsStr.substr(
                pos, comma == std::string::npos
                         ? std::string::npos
                         : comma - pos)));
            if (comma == std::string::npos)
                break;
            pos = comma + 1;
        }
    }
    bool csvOutput = false, rawOutput = false;
    for (const auto& output : outputs) {
        if (output == "resonances")
            csvOutput = true;
        else if (output == "raw_data")
            rawOutput = true;
        else
            throw CommandError("Unsupported output '" + output +
                               "', only 'resonances' and 'raw_data' are "
                               "supported");
    }
    if (outputs.empty())
        throw CommandError("No output specified, at least one of "
                           "'resonances' or 'raw_data' must be set in "
                           "OUTPUT parameter");

    std::string nameSuffix =
        gcmd->get("NAME", timestampName());
    if (!isValidNameSuffix(nameSuffix))
        throw CommandError("Invalid NAME parameter");

    ShaperCalibrate helperObj(printer_);
    ShaperCalibrate* helper = csvOutput ? &helperObj : nullptr;

    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<TestAxis> axes{*axis};
    auto results = co_await runTest(
        gcmd, axes, helper, nameSuffix,
        rawOutput ? std::optional<std::string>(nameSuffix) : std::nullopt,
        hasChips ? &accelChips : nullptr, testPoint);
    const auto& data = results.front().data;
    if (csvOutput) {
        const std::string csvName = saveCalibrationData(
            "resonances", nameSuffix, helperObj, *axis, *data,
            nullptr, testPoint, getMaxCalibrationFreq());
        gcmd->responder()->respondInfo("Resonances data written to " + csvName +
                          " file");
    }
    co_return;
}

// -- Upstream cmd_SHAPER_CALIBRATE ------------------------------------------

Task<void> ResonanceTester::shaperCalibrateRun(
    std::shared_ptr<GcodeCommand> gcmd)
{
    std::vector<TestAxis> calibrateAxes;
    if (gcmd->params().find("AXIS") == nullptr) {
        calibrateAxes.emplace_back("x");
        calibrateAxes.emplace_back("y");
    } else {
        const std::string axisStr = toLower(gcmd->get("AXIS"));
        if (axisStr.size() != 1 ||
            axisStr.find_first_of("xyz") == std::string::npos)
            throw CommandError("Unsupported axis '" + axisStr + "'");
        calibrateAxes.emplace_back(axisStr);
    }
    // Upstream `if chips_str:` — empty string means no CHIPS.
    const std::string chipsStr = gcmd->get("CHIPS", std::string());
    std::vector<std::shared_ptr<PrinterObject>> accelChips;
    const bool hasChips = !chipsStr.empty();
    if (hasChips)
        accelChips = parseChips(*gcmd, chipsStr);

    // Upstream gcmd.get_float("MAX_SMOOTHING", self.max_smoothing,
    // minval=0.05): param wins, else the config value (possibly None).
    std::optional<double> maxSmooth;
    if (gcmd->params().find("MAX_SMOOTHING") != nullptr)
        maxSmooth = gcmd->getFloat("MAX_SMOOTHING",
                                   maxSmoothing_.value_or(0.), 0.05);
    else
        maxSmooth = maxSmoothing_;

    std::string nameSuffix = gcmd->get("NAME", timestampName());
    if (!isValidNameSuffix(nameSuffix))
        throw CommandError("Invalid NAME parameter");

    InputShaper* inputShaper = lookupObj<InputShaper>(*printer_,
                                                      "input_shaper");
    GcodeDispatch* gcode = gcode_;
    PrinterConfig* configfile =
        lookupObj<PrinterConfig>(*printer_, "configfile");
    if (!configfile)
        throw CommandError("configfile object not available");
    ToolHead* toolhead = lookupObj<ToolHead>(*printer_, "toolhead");
    if (!toolhead)
        throw CommandError("toolhead object not available");

    ShaperCalibrate helperObj(printer_);
    auto results = co_await runTest(gcmd, calibrateAxes, &helperObj,
                                    nameSuffix, std::nullopt,
                                    hasChips ? &accelChips : nullptr,
                                    std::nullopt);

    for (size_t i = 0; i < calibrateAxes.size(); ++i) {
        const TestAxis& axis = calibrateAxes[i];
        const std::string& axisName = axis.getName();
        gcmd->responder()->respondInfo(
            "Calculating the best input shaper parameters for " +
            axisName + " axis");
        auto data = results[i].data;
        if (!data)
            throw CommandError("Internal error: missing calibration "
                               "data for axis " + axisName);
        data->normalizeToFrequencies();
        const double systime = printer_->reactor().monotonic();
        const StatusMap toolheadInfo = toolhead->getStatus(systime);
        const double scv =
            statusDouble(toolheadInfo, "square_corner_velocity", 5.);
        const double maxFreq = getMaxCalibrationFreq();
        ShaperFitParams fitParams;
        fitParams.scv = scv;
        fitParams.maxFreq = maxFreq;
        fitParams.maxSmoothing = maxSmooth;
        GcodeCommand* gcmdRaw = gcmd.get();
        auto [bestShaper, allShapers] = helperObj.findBestShaper(
            {data}, kShaperCalAutotuneShapers, fitParams,
            [gcmdRaw](const std::string& msg) {
                gcmdRaw->responder()->respondInfo(msg);
            });
        gcmd->responder()->respondInfo(std::format(
            "Recommended shaper_type_{} = {}, shaper_freq_{} = {:.1f} Hz",
            axisName, bestShaper.name, axisName, bestShaper.freq));
        if (inputShaper && gcode)
            helperObj.applyParams(*inputShaper, *gcode, axisName,
                                  bestShaper.name, bestShaper.freq);
        helperObj.saveParams(*configfile, axisName, bestShaper.name,
                             bestShaper.freq);
        const std::string csvName = saveCalibrationData(
            "calibration_data", nameSuffix, helperObj, axis, *data,
            &allShapers, std::nullopt, maxFreq);
        gcmd->responder()->respondInfo("Shaper calibration data written to " + csvName +
                          " file");
    }
    gcmd->responder()->respondInfo(
        "The SAVE_CONFIG command will update the printer config file\n"
        "with these parameters and restart the printer.");
    co_return;
}

// -- Upstream cmd_MEASURE_AXES_NOISE ----------------------------------------

Task<void> ResonanceTester::measureAxesNoiseRun(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const double measTime = gcmd->getFloat("MEAS_TIME", 2.,
                                           std::nullopt, std::nullopt, 0.);
    struct RawClient {
        std::string chipAxis;
        std::shared_ptr<AccelQueryHelper> client;
    };
    std::vector<RawClient> rawValues;
    for (const auto& [chipAxis, chipObj] : accelChips_) {
        auto* chip = dynamic_cast<IAccelChip*>(chipObj.get());
        if (!chip)
            continue;
        rawValues.push_back({chipAxis, chip->startInternalClient()});
    }
    ToolHead* toolhead = lookupObj<ToolHead>(*printer_, "toolhead");
    if (!toolhead)
        throw CommandError("toolhead object not available");
    toolhead->dwell(measTime);
    for (auto& rv : rawValues)
        co_await rv.client->finishMeasurements();

    ShaperCalibrate helperObj(printer_);
    for (auto& rv : rawValues) {
        if (!rv.client->hasValidSamples())
            throw CommandError(rv.chipAxis +
                               "-axis accelerometer measured no data");
        auto data = helperObj.processAccelerometerData(
            "", rv.client->getSamples());
        const double vx = std::accumulate(data->psdX().begin(),
                                          data->psdX().end(), 0.) /
                          std::max<size_t>(data->psdX().size(), 1);
        const double vy = std::accumulate(data->psdY().begin(),
                                          data->psdY().end(), 0.) /
                          std::max<size_t>(data->psdY().size(), 1);
        const double vz = std::accumulate(data->psdZ().begin(),
                                          data->psdZ().end(), 0.) /
                          std::max<size_t>(data->psdZ().size(), 1);
        gcmd->responder()->respondInfo(std::format(
            "Axes noise for {}-axis accelerometer: {:.6f} (x), "
            "{:.6f} (y), {:.6f} (z)",
            rv.chipAxis, vx, vy, vz));
    }
    co_return;
}

// -- Upstream _run_test ------------------------------------------------------

Task<std::vector<AxisTestResult>> ResonanceTester::runTest(
    const std::shared_ptr<GcodeCommand>& gcmd,
    const std::vector<TestAxis>& axes, ShaperCalibrate* helper,
    const std::string& nameSuffix,
    const std::optional<std::string>& rawNameSuffix,
    const std::vector<std::shared_ptr<PrinterObject>>* accelChips,
    const std::optional<std::array<double, 3>>& testPoint)
{
    ToolHead* toolhead = lookupObj<ToolHead>(*printer_, "toolhead");
    if (!toolhead)
        throw CommandError("toolhead object not available");
    std::vector<AxisTestResult> calibrationData(axes.size());

    std::vector<bool> hasZ;
    for (const auto& a : axes)
        hasZ.push_back(a.getDir()[2] != 0.);
    const bool allZ = std::all_of(hasZ.begin(), hasZ.end(),
                                  [](bool v) { return v; });
    const bool anyZ = std::any_of(hasZ.begin(), hasZ.end(),
                                  [](bool v) { return v; });
    if (allZ != anyZ)
        throw CommandError(
            "Cannot test Z axis together with other axes");
    generator_.prepareTest(*gcmd, allZ);

    std::vector<std::array<double, 3>> testPoints;
    if (testPoint)
        testPoints.push_back(*testPoint);
    else
        testPoints = probePoints_;

    for (const auto& point : testPoints) {
        toolhead->manualMove({point[0], point[1], point[2]}, moveSpeed_);
        if (testPoints.size() > 1 || testPoint) {
            gcmd->responder()->respondInfo(std::format(
                "Probing point ({:.3f}, {:.3f}, {:.3f})", point[0],
                point[1], point[2]));
        }
        for (size_t ai = 0; ai < axes.size(); ++ai) {
            const TestAxis& axis = axes[ai];
            co_await toolhead->waitMovesTask();
            toolhead->dwell(0.500);
            if (axes.size() > 1)
                gcmd->responder()->respondInfo("Testing axis " + axis.getName());

            struct RawValue {
                std::string chipAxis; // upstream chip_axis (unused label)
                std::shared_ptr<AccelQueryHelper> client;
                std::string chipName;
            };
            std::vector<RawValue> rawValues;
            if (!accelChips) {
                for (const auto& [chipAxis, chipObj] : accelChips_) {
                    auto* chip =
                        dynamic_cast<IAccelChip*>(chipObj.get());
                    if (!chip || !axis.matches(chipAxis))
                        continue;
                    rawValues.push_back(
                        {chipAxis, chip->startInternalClient(),
                         chip->name()});
                }
            } else {
                for (const auto& chipObj : *accelChips) {
                    auto* chip =
                        dynamic_cast<IAccelChip*>(chipObj.get());
                    if (!chip)
                        continue;
                    rawValues.push_back(
                        {axis.getName(), chip->startInternalClient(),
                         chip->name()});
                }
            }
            if (rawValues.empty())
                throw CommandError(
                    "No accelerometers specified that can measure"
                    " resonances over axis '" +
                    axis.getName() + "'");

            const auto testSeq = generator_.genTest();
            // Upstream gcmd.get_int('INPUT_SHAPING', 0).
            const bool inputShaping =
                gcmd->getInt("INPUT_SHAPING", 0) != 0;
            co_await executor_.runTest(testSeq, axis, gcmd, inputShaping);
            // Upstream filename point: the current probe point, only
            // when multiple test points were used.
            const std::optional<std::array<double, 3>> filePoint =
                testPoints.size() > 1
                    ? std::optional<std::array<double, 3>>(point)
                    : std::nullopt;
            for (auto& rv : rawValues) {
                co_await rv.client->finishMeasurements();
                if (rawNameSuffix) {
                    const std::string rawName = getFilename(
                        "raw_data", *rawNameSuffix, &axis, filePoint,
                        (accelChips || rawValues.size() > 1)
                            ? std::optional<std::string>(rv.chipName)
                            : std::nullopt);
                    rv.client->writeToFile(rawName);
                    gcmd->responder()->respondInfo(
                        "Writing raw accelerometer data to " + rawName +
                        " file");
                }
            }
            if (!helper)
                continue;
            for (auto& rv : rawValues) {
                if (!rv.client->hasValidSamples())
                    throw CommandError("accelerometer '" + rv.chipName +
                                       "' measured no data");
                const std::string name = getFilename(
                    "resonances", nameSuffix, &axis, filePoint,
                    (accelChips || rawValues.size() > 1)
                        ? std::optional<std::string>(rv.chipName)
                        : std::nullopt);
                auto newData = helper->processAccelerometerData(
                    name, rv.client->getSamples());
                if (!calibrationData[ai].data)
                    calibrationData[ai].data = newData;
                else
                    calibrationData[ai].data->addData(newData);
            }
        }
    }
    co_return calibrationData;
}

// -- Upstream helpers ---------------------------------------------------------

std::optional<TestAxis> ResonanceTester::parseAxis(GcodeCommand& gcmd,
                                                   const std::string& rawAxis)
{
    (void)gcmd;
    // Upstream lowercases raw_axis in place — error messages below use
    // the lowercased form.
    const std::string lower = toLower(rawAxis);
    if (lower == "x" || lower == "y" || lower == "z")
        return TestAxis(lower);
    // Split on ',' — 2 or 3 components ("" splits to a single "").
    std::vector<std::string> dirs;
    size_t pos = 0;
    while (true) {
        size_t comma = lower.find(',', pos);
        dirs.push_back(trim(lower.substr(
            pos, comma == std::string::npos ? std::string::npos
                                            : comma - pos)));
        if (comma == std::string::npos)
            break;
        pos = comma + 1;
    }
    if (dirs.size() != 2 && dirs.size() != 3)
        throw CommandError("Invalid format of axis '" + lower + "'");
    std::array<double, 3> dir{};
    try {
        // Python float() is strict — ConfigFile::parseFloat rejects
        // trailing garbage that std::stod would silently accept.
        dir[0] = ConfigFile::parseFloat(dirs[0]);
        dir[1] = ConfigFile::parseFloat(dirs[1]);
        dir[2] = dirs.size() == 3 ? ConfigFile::parseFloat(dirs[2]) : 0.;
    } catch (const std::exception&) {
        throw CommandError("Unable to parse axis direction '" + lower +
                           "'");
    }
    return TestAxis(dir);
}

std::vector<std::shared_ptr<PrinterObject>> ResonanceTester::parseChips(
    GcodeCommand& gcmd, const std::optional<std::string>& chips)
{
    (void)gcmd;
    std::vector<std::shared_ptr<PrinterObject>> parsed;
    if (!chips)
        return parsed;
    size_t pos = 0;
    while (pos <= chips->size()) {
        size_t comma = chips->find(',', pos);
        std::string name = trim(chips->substr(
            pos, comma == std::string::npos ? std::string::npos
                                            : comma - pos));
        auto obj = printer_->lookupObject(name, nullptr);
        if (!obj)
            throw CommandError("Name '" + name +
                               "' is not valid for CHIPS parameter");
        auto* chip = dynamic_cast<IAccelChip*>(obj.get());
        if (!chip)
            throw CommandError("'" + name +
                               "' is not an accelerometer");
        parsed.push_back(obj);
        if (comma == std::string::npos)
            break;
        pos = comma + 1;
    }
    return parsed;
}

double ResonanceTester::getMaxCalibrationFreq() const
{
    return 1.5 * generator_.getMaxFreq();
}

std::pair<double, double> lookupZLimitsImpl(PrinterConfig& configfile)
{
    const StatusMap status = configfile.getStatus();
    const StatusMap* settings = nullptr;
    if (const auto it = status.items.find("settings");
        it != status.items.end())
        settings = statusMap(it->second);
    const StatusMap* printerCfg = nullptr;
    if (settings) {
        if (const auto it = settings->items.find("printer");
            it != settings->items.end())
            printerCfg = statusMap(it->second);
    }
    if (!printerCfg)
        // Upstream sconfig['printer'] -> AttributeError/KeyError:
        // internal error, not a clean command error.
        throw ConfigError("Unable to determine printer Z limits");
    double maxZVelocity =
        printerCfg->items.count("max_z_velocity")
            ? statusDouble(*printerCfg, "max_z_velocity",
                           std::numeric_limits<double>::quiet_NaN())
            : std::numeric_limits<double>::quiet_NaN();
    if (std::isnan(maxZVelocity))
        maxZVelocity = statusDouble(*printerCfg, "max_velocity",
                                    std::numeric_limits<double>::quiet_NaN());
    double maxZAccel =
        printerCfg->items.count("max_z_accel")
            ? statusDouble(*printerCfg, "max_z_accel",
                           std::numeric_limits<double>::quiet_NaN())
            : std::numeric_limits<double>::quiet_NaN();
    if (std::isnan(maxZAccel))
        maxZAccel = statusDouble(*printerCfg, "max_accel",
                                 std::numeric_limits<double>::quiet_NaN());
    if (std::isnan(maxZVelocity) || std::isnan(maxZAccel))
        throw ConfigError("Unable to determine printer Z limits");
    return {maxZVelocity, maxZAccel};
}

bool ResonanceTester::isValidNameSuffix(const std::string& nameSuffix)
{
    if (nameSuffix.empty())
        return false;
    for (char c : nameSuffix) {
        if (c == '-' || c == '_')
            continue;
        if (!std::isalnum(static_cast<unsigned char>(c)))
            return false;
    }
    return true;
}

std::string ResonanceTester::getFilename(
    const std::string& base, const std::string& nameSuffix,
    const TestAxis* axis,
    const std::optional<std::array<double, 3>>& point,
    const std::optional<std::string>& chipName) const
{
    std::string name = base;
    if (axis)
        name += "_" + axis->getName();
    if (chipName) {
        name += "_";
        for (char c : *chipName)
            name += (c == ' ') ? '_' : c;
    }
    if (point) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "_%.3f_%.3f_%.3f", (*point)[0],
                      (*point)[1], (*point)[2]);
        name += buf;
    }
    name += "_" + nameSuffix;
    return "/tmp/" + name + ".csv";
}

std::string ResonanceTester::saveCalibrationData(
    const std::string& baseName, const std::string& nameSuffix,
    ShaperCalibrate& helper, const TestAxis& axis,
    const CalibrationData& calibrationData,
    const std::vector<CalibrationResult>* allShapers,
    const std::optional<std::array<double, 3>>& point,
    std::optional<double> maxFreq) const
{
    const std::string output =
        getFilename(baseName, nameSuffix, &axis, point);
    helper.saveCalibrationData(output, calibrationData, allShapers,
                               maxFreq);
    return output;
}

// -- Module registration ------------------------------------------------------

std::shared_ptr<PrinterObject> loadResonanceTester(ConfigWrapper& config)
{
    return std::make_shared<ResonanceTester>(config);
}

void registerResonanceTesterModule(ModuleRegistry& registry)
{
    registry.registerModule("resonance_tester", ModuleKind::Support,
                            loadResonanceTester);
}

} // namespace tether::klipper::host
