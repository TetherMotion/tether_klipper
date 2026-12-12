// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file ProbeAngle.cpp
 * @brief KLIPPY-065 host2 port of klippy/extras/angle.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * SPI magnetic angle sensor support: AngleCalibration (stepper-phase
 * calibration via ANGLE_CALIBRATE), five sensor helpers
 * (a1333/as5047d/tle5012b/mt6816/mt6826s), and the Angle bulk-sensor
 * object ([angle NAME] prefix sections).
 *
 * Upstream differences:
 *   - numpy lstsq in load_calibration is replaced by normal-equations
 *     Gaussian elimination (the design matrix has exactly two nonzeros
 *     per row; full_steps >= calibration_count in practice).
 *   - The webhooks mux endpoint (angle/dump_angle) mirrors upstream's
 *     batch_bulk.add_mux_endpoint registration.
 *   - G-code handlers that touch the MCU are reactor Tasks scheduled
 *     through the guarded-command pattern (GcodeHandler is synchronous).
 */

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <format>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/TmcDriver.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream MIN_MSG_TIME.
constexpr double kMinMsgTime = 0.100;
/// Upstream TCODE_ERROR.
constexpr int kTcodeError = 0xff;
/// Upstream CALIBRATION_BITS / ANGLE_BITS.
constexpr int kCalibrationBits = 6;
constexpr int kCalibrationCount = 1 << kCalibrationBits; // 64
constexpr int kAngleBits = 16;
constexpr int64_t kAngleMax = int64_t{1} << kAngleBits; // 65536
/// Upstream BYTES_PER_SAMPLE / SAMPLES_PER_BLOCK.
constexpr int kBytesPerSample = 3;
constexpr size_t kSamplesPerBlock = kMaxBulkMsgSize / kBytesPerSample;
/// Upstream SAMPLE_PERIOD / BATCH_UPDATES.
constexpr double kSamplePeriod = 0.000400;
constexpr double kBatchUpdates = 0.100;
/// Upstream TRINAMIC_DRIVERS.
constexpr const char* kTrinamicDrivers[] = {
    "tmc2130", "tmc2208", "tmc2209", "tmc2240", "tmc2660", "tmc5160",
};

/// protocol::ParamValue helpers (same shape as McuSpi.cpp).
protocol::ParamValue anglePi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

protocol::ParamValue anglePb(const std::vector<uint8_t>& bytes)
{
    protocol::ParamValue pv;
    pv.bytes = bytes;
    pv.isInteger = false;
    return pv;
}

/// Extract a byte-string field ('data'/'response') from ResponseParams.
const std::string& angleRespBytes(const ResponseParams& params,
                                  const char* name)
{
    static const std::string empty;
    auto it = params.items.find(name);
    if (it == params.items.end())
        return empty;
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return empty;
}

/// Extract an integer field from ResponseParams.
int64_t angleParamInt(const ResponseParams& params, const char* name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return 0;
    if (const auto* v = std::get_if<int64_t>(&it->second.data))
        return *v;
    if (const auto* v = std::get_if<double>(&it->second.data))
        return static_cast<int64_t>(*v);
    if (const auto* v = std::get_if<std::string>(&it->second.data)) {
        try {
            return std::stoll(*v);
        }
        catch (...) {
            return 0;
        }
    }
    return 0;
}

/// Extract a uint8 field.
uint8_t angleByte(const std::string& data, size_t idx)
{
    return idx < data.size() ? static_cast<uint8_t>(data[idx]) : 0;
}

/// Extract a double field from a StatusValue (statusDouble rows).
double angleStatusDouble(const StatusValue& v, double def = 0.)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return def;
}

/// StatusValue -> StatusList pointer (statusArray stores a
/// unique_ptr<StatusList>).
const StatusList* angleAsList(const StatusValue& v)
{
    if (const auto* p =
            std::get_if<std::unique_ptr<StatusList>>(&v.data))
        return p->get();
    return nullptr;
}

/// Python round(x, 6) — round-half-even.
double angleRound6(double v)
{
    return std::nearbyint(v * 1e6) / 1e6;
}

/// Python int(x) truncation toward zero for doubles.
int64_t anglePyInt(double v)
{
    return v >= 0 ? static_cast<int64_t>(v)
                 : -static_cast<int64_t>(-v);
}

/// Python % on possibly-negative dividend (sign of divisor).
int64_t anglePyMod(int64_t a, int64_t b)
{
    const int64_t r = a % b;
    return (r != 0 && ((r < 0) != (b < 0))) ? r + b : r;
}

/// Python arithmetic right shift (floor) for possibly-negative values.
int64_t angleFloorShift(int64_t v, int bits)
{
    if (v >= 0)
        return v >> bits;
    return -(((-v) + (int64_t{1} << bits) - 1) >> bits);
}

/// Python float % (fmod with divisor sign).
double anglePyFmod(double a, double b)
{
    double r = std::fmod(a, b);
    if (r != 0 && ((r < 0) != (b < 0)))
        r += b;
    return r;
}

/// gcmd.get(name, parser=int(x,0), minval, maxval) equivalent
/// (mirrors AccelSensors.cpp gcmdIntBase0).
int64_t angleGcmdIntBase0(GcodeCommand& gcmd, const std::string& name,
                          int64_t minval, int64_t maxval)
{
    const std::string raw = gcmd.get(name);
    int64_t v = 0;
    try {
        size_t used = 0;
        v = std::stoll(raw, &used, 0);
        if (used != raw.size())
            throw std::invalid_argument("trailing chars");
    }
    catch (const std::exception&) {
        throw CommandError("Invalid value for '" + name + "': '" + raw +
                           "'");
    }
    if (v < minval || v > maxval)
        throw CommandError("Value for '" + name + "' out of range");
    return v;
}

/// Keep a fire-and-forget Task alive on the printer-lifetime
/// manual_probe object (or detach as a last resort) — same pattern as
/// ProbeEddyCurrent.cpp.
void angleSchedule(Printer& printer, Task<void> task)
{
    auto obj = printer.lookupObject("manual_probe", nullptr);
    auto* mp = obj ? dynamic_cast<ManualProbe*>(obj.get()) : nullptr;
    if (mp) {
        mp->addPendingTask(std::move(task));
    }
    else {
        task.detach();
    }
}

/// Last whitespace-delimited word of a config section name
/// ("angle my_sensor" -> "my_sensor").
std::string angleLastWord(const std::string& section)
{
    size_t end = section.size();
    while (end > 0 &&
           std::isspace(static_cast<unsigned char>(section[end - 1])))
        --end;
    size_t start = end;
    while (start > 0 &&
           !std::isspace(static_cast<unsigned char>(section[start - 1])))
        --start;
    return section.substr(start, end - start);
}

/// Second whitespace-delimited word (upstream split()[1]); falls back to
/// the last word for degenerate single-word sections.
std::string angleSecondWord(const std::string& section)
{
    std::vector<std::string> words;
    size_t pos = 0;
    while (pos < section.size()) {
        while (pos < section.size() &&
               std::isspace(static_cast<unsigned char>(section[pos])))
            ++pos;
        const size_t start = pos;
        while (pos < section.size() &&
               !std::isspace(static_cast<unsigned char>(section[pos])))
            ++pos;
        if (pos > start)
            words.emplace_back(section.substr(start, pos - start));
    }
    if (words.size() >= 2)
        return words[1];
    return words.empty() ? std::string{} : words.back();
}

/// Lookup a StatusValue as int64 (configfile settings values are stored
/// as strings by the access tracker, but accept ints too).
int64_t angleStatusInt(const StatusValue& v)
{
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return *i;
    if (const auto* d = std::get_if<double>(&v.data))
        return static_cast<int64_t>(*d);
    if (const auto* s = std::get_if<std::string>(&v.data)) {
        try {
            return std::stoll(*s);
        }
        catch (...) {
            return 0;
        }
    }
    return 0;
}

/// Read {microsteps, full_steps_per_rotation} for a stepper section via
/// configfile get_status()['settings'] (upstream AngleCalibration.
/// get_microsteps / HelperMT6826S.get_microsteps).
std::pair<int64_t, int64_t> angleGetMicrosteps(Printer& printer,
                                             const std::string& stepper)
{
    auto cfgObj = printer.lookupObject("configfile", nullptr);
    auto* configfile = dynamic_cast<PrinterConfig*>(cfgObj.get());
    if (!configfile)
        throw CommandError("configfile object not available");
    const StatusMap cstatus = configfile->getStatus();
    auto settingsIt = cstatus.items.find("settings");
    if (settingsIt == cstatus.items.end())
        throw CommandError("configfile settings not available");
    const StatusMap* settings = nullptr;
    if (const auto* p = std::get_if<std::unique_ptr<StatusMap>>(
            &settingsIt->second.data))
        settings = p->get();
    if (!settings)
        throw CommandError("configfile settings not available");
    auto secIt = settings->items.find(stepper);
    if (secIt == settings->items.end())
        throw CommandError("stepper '" + stepper + "' not in configfile "
                           "settings");
    const StatusMap* section = nullptr;
    if (const auto* p =
            std::get_if<std::unique_ptr<StatusMap>>(&secIt->second.data))
        section = p->get();
    if (!section)
        throw CommandError("stepper '" + stepper + "' not in configfile "
                           "settings");
    auto getOpt = [&](const char* opt) -> int64_t {
        auto it = section->items.find(opt);
        if (it == section->items.end())
            throw CommandError(std::format(
                "Option '{}' in section '{}' is not accessed",
                opt, stepper));
        return angleStatusInt(it->second);
    };
    return {getOpt("microsteps"), getOpt("full_steps_per_rotation")};
}

// ---------------------------------------------------------------------------
// AngleCalibration (upstream angle.AngleCalibration)
// ---------------------------------------------------------------------------

class AngleCalibration {
public:
    /// One (time, angle) sample pair.
    using Sample = std::pair<double, int64_t>;

    explicit AngleCalibration(ConfigWrapper& config)
        : printer_(config.getPrinter()), name_(config.getName())
    {
        stepperName_ = config.getOr("stepper", std::nullopt, true);
        if (!stepperName_.has_value())
            return; // No calibration (upstream early return)
        // Upstream sconfig.getint('microsteps', note_valid=False) —
        // validates the option exists without recording the access.
        auto sconfig = config.getSection(*stepperName_);
        (void)sconfig.getInt("microsteps", std::nullopt, std::nullopt,
                             false);
        // Current calibration data
        mcuPosOffset_ = std::nullopt;
        anglePhaseOffset_ = 0.;
        calibrationReversed_ = false;
        if (auto cal = config.getOr("calibrate", std::nullopt, true)) {
            std::vector<double> angles;
            size_t pos = 0;
            while (pos <= cal->size()) {
                size_t comma = cal->find(',', pos);
                std::string d = cal->substr(
                    pos, comma == std::string::npos
                             ? std::string::npos
                             : comma - pos);
                // strip whitespace
                size_t b = d.find_first_not_of(" \t\r\n");
                size_t e = d.find_last_not_of(" \t\r\n");
                d = (b == std::string::npos) ? std::string{}
                                             : d.substr(b, e - b + 1);
                if (!d.empty())
                    angles.push_back(std::stod(d));
                if (comma == std::string::npos)
                    break;
                pos = comma + 1;
            }
            loadCalibration(angles);
        }
        // Register commands/events
        printer_->registerEventHandler(
            "stepper:sync_mcu_position",
            [this](const EventArgs& args) {
                handleSyncMcuPos(args);
                return statusNull();
            });
        printer_->registerEventHandler(
            "klippy:connect", [this](const EventArgs&) {
                connect();
                return statusNull();
            });
        gcode_ = advLookupGcode(*printer_);
        if (gcode_) {
            const std::string cname = angleLastWord(name_);
            gcode_->registerMuxCommand(
                "ANGLE_CALIBRATE", "CHIP", cname,
                [this](GcodeCommand& gcmd) {
                    auto durable = advDurableGcmd(*gcode_, gcmd);
                    const std::string cmdName = gcmd.command();
                    angleSchedule(*printer_,
                                  advRunGuarded(cmdAngleCalibrate(durable),
                                                *printer_, *gcode_,
                                                cmdName));
                },
                "Calibrate angle sensor to stepper motor");
        }
    }

    bool enabled() const { return stepperName_.has_value(); }

    /// Wire the BatchBulkHelper that feeds doCalibrationMoves (the
    /// Angle object owns it; calibration is constructed first).
    void setBatchBulk(BatchBulkHelper* bb) { batchBulk_ = bb; }

    /// Upstream apply_calibration — mutates samples in place, returns
    /// the commanded-position offset (nullopt when unavailable).
    std::optional<double> applyCalibration(std::vector<Sample>& samples);

private:
    void handleSyncMcuPos(const EventArgs& args)
    {
        // Host2 sends the stepper name (StatusValue cannot carry object
        // pointers); upstream compares mcu_stepper.get_name().
        if (args.empty())
            return;
        if (const auto* s = std::get_if<std::string>(&args[0].data)) {
            if (*s == *stepperName_)
                mcuPosOffset_ = std::nullopt;
        }
    }

    void calcMcuPosOffset(const Sample& sample)
    {
        // Lookup phase information
        if (!tmcDriver_)
            return;
        const auto [mcuPhaseOffset, phases] = tmcDriver_->getPhaseOffset();
        if (!mcuPhaseOffset.has_value())
            return;
        // Find mcu position at time of sample
        const auto& [angleTime, anglePos] = sample;
        const int64_t mcuPos = mcuStepper_->getPastMcuPosition(angleTime);
        // Convert angle_pos to mcu_pos units
        const auto [microsteps, fullSteps] = getMicrosteps();
        const double angleToMcuPos =
            static_cast<double>(fullSteps) * microsteps /
            static_cast<double>(kAngleMax);
        const double angleMpos =
            static_cast<double>(anglePos) * angleToMcuPos;
        // Calculate adjustment for stepper phases.  Upstream uses
        // Python % (float, sign of divisor) then conditional subtract.
        double phaseDiff =
            std::fmod((angleMpos +
                      anglePhaseOffset_ * angleToMcuPos) -
                         (static_cast<double>(mcuPos) +
                          static_cast<double>(*mcuPhaseOffset)),
                     static_cast<double>(phases));
        if (phaseDiff < 0)
            phaseDiff += phases;
        if (phaseDiff > phases / 2)
            phaseDiff -= phases;
        // Store final offset (upstream keeps it as a float; the host2
        // mcuToCommandedPosition takes int64 steps, so keep double and
        // convert via stepDist/mcuPositionOffset below).
        mcuPosOffset_ =
            static_cast<double>(mcuPos) - (angleMpos - phaseDiff);
    }

    /// Upstream load_calibration — linear-interpolation buckets solved
    /// via least squares (numpy lstsq -> normal equations here).
    void loadCalibration(const std::vector<double>& anglesIn)
    {
        const int bucketSize =
            static_cast<int>(kAngleMax) / kCalibrationCount;
        const int fullSteps = static_cast<int>(anglesIn.size());
        const double nominalStep =
            static_cast<double>(kAngleMax) / fullSteps;
        // First index of the minimum angle (upstream angles.index(min)).
        const auto minIt =
            std::min_element(anglesIn.begin(), anglesIn.end());
        const int minIdx =
            static_cast<int>(minIt - anglesIn.begin());
        anglePhaseOffset_ = (minIdx & 3) * nominalStep;
        calibrationReversed_ =
            anglesIn[anglesIn.size() - 2] > anglesIn.back();
        std::vector<double> angles = anglesIn;
        if (calibrationReversed_)
            std::reverse(angles.begin(), angles.end());
        const auto minIt2 =
            std::min_element(angles.begin(), angles.end());
        const int firstStep =
            static_cast<int>(minIt2 - angles.begin());
        std::rotate(angles.begin(), angles.begin() + firstStep,
                    angles.end());

        // Build the design matrix rows on the fly: each row has two
        // nonzeros (bucket, bucket+1 mod 64).  Accumulate the normal
        // equations M = A^T A (64x64) and v = A^T b directly.
        std::vector<std::vector<double>> m(kCalibrationCount,
                                           std::vector<double>(
                                               kCalibrationCount, 0.));
        std::vector<double> v(kCalibrationCount, 0.);
        for (int step = 0; step < fullSteps; ++step) {
            const double angle = angles[step];
            const int64_t intAngle =
                anglePyInt(angle + .5) % kAngleMax;
            const int bucket =
                static_cast<int>(intAngle / bucketSize);
            const int bucketStart = bucket * bucketSize;
            const double angDiff = angle - bucketStart;
            const double angDiffPer = angDiff / bucketSize;
            const int b0 = bucket % kCalibrationCount;
            const int b1 = (bucket + 1) % kCalibrationCount;
            double ans = step * nominalStep;
            if (bucket + 1 >= kCalibrationCount)
                ans -= angDiffPer * kAngleMax;
            const double w0 = 1. - angDiffPer;
            const double w1 = angDiffPer;
            // M += w_i * w_j ; v += w_i * ans
            m[b0][b0] += w0 * w0;
            m[b0][b1] += w0 * w1;
            m[b1][b0] += w1 * w0;
            m[b1][b1] += w1 * w1;
            v[b0] += w0 * ans;
            v[b1] += w1 * ans;
        }
        // Solve M x = v via Gaussian elimination with partial pivoting.
        // (numpy.linalg.lstsq minimum-norm behaviour is approximated:
        // zero pivots yield zero solution components.)
        const int n = kCalibrationCount;
        for (int col = 0; col < n; ++col) {
            int piv = col;
            for (int r = col + 1; r < n; ++r)
                if (std::abs(m[r][col]) > std::abs(m[piv][col]))
                    piv = r;
            if (piv != col) {
                std::swap(m[piv], m[col]);
                std::swap(v[piv], v[col]);
            }
            const double d = m[col][col];
            if (std::abs(d) < 1e-12)
                continue;
            for (int r = col + 1; r < n; ++r) {
                const double f = m[r][col] / d;
                if (f == 0.)
                    continue;
                for (int c = col; c < n; ++c)
                    m[r][c] -= f * m[col][c];
                v[r] -= f * v[col];
            }
        }
        std::vector<double> sol(n, 0.);
        for (int col = n - 1; col >= 0; --col) {
            double sum = v[col];
            for (int c = col + 1; c < n; ++c)
                sum -= m[col][c] * sol[c];
            const double d = m[col][col];
            sol[col] = std::abs(d) < 1e-12 ? 0. : sum / d;
        }
        calibration_.clear();
        calibration_.reserve(n + 1);
        for (double s : sol)
            calibration_.push_back(anglePyInt(s + .5));
        calibration_.push_back(calibration_.front() + kAngleMax);
    }

    TmcDriver* lookupTmc()
    {
        for (const char* driver : kTrinamicDrivers) {
            const std::string driverName =
                std::string(driver) + " " + *stepperName_;
            auto module = printer_->lookupObject(driverName, nullptr);
            if (module) {
                tmcModule_ = module;
                tmcDriver_ = dynamic_cast<TmcDriver*>(module.get());
                return tmcDriver_;
            }
        }
        throw CommandError("Unable to find TMC driver for " +
                           *stepperName_);
    }

    void connect()
    {
        lookupTmc();
        auto fmoveObj = printer_->lookupObject("force_move", nullptr);
        auto* fmove = dynamic_cast<ForceMove*>(fmoveObj.get());
        if (!fmove)
            throw CommandError("force_move object not available");
        mcuStepper_ = fmove->lookupStepper(*stepperName_);
    }

    std::pair<int64_t, int64_t> getMicrosteps() const
    {
        return angleGetMicrosteps(*printer_, *stepperName_);
    }

    int getStepperPhase()
    {
        if (!tmcDriver_)
            throw CommandError("Driver phase not known for " +
                               *stepperName_);
        const auto [mcuPhaseOffset, phases] =
            tmcDriver_->getPhaseOffset();
        if (!mcuPhaseOffset.has_value())
            throw CommandError("Driver phase not known for " +
                               *stepperName_);
        const int64_t mcuPos = mcuStepper_->getMcuPosition();
        return static_cast<int>(
            anglePyMod(mcuPos + *mcuPhaseOffset, phases));
    }

    /// Upstream do_calibration_moves — returns (fcal, rcal) maps of
    /// step index -> raw angle samples.
    Task<std::pair<std::map<int, std::vector<double>>,
                   std::map<int, std::vector<double>>>>
    doCalibrationMoves()
    {
        using CalMap = std::map<int, std::vector<double>>;
        // Start data collection.  msgs/isFinished are shared_ptrs because
        // the client callback outlives this coroutine (it unregisters
        // itself on the next batch after isFinished flips).
        auto msgs = std::make_shared<std::vector<StatusMap>>();
        auto isFinished = std::make_shared<bool>(false);
        if (batchBulk_)
            batchBulk_->addClient(
                [msgs, isFinished](const StatusMap& msg) {
                    if (*isFinished)
                        return false;
                    msgs->push_back(cloneStatusMap(msg));
                    return true;
                });
        // Move stepper several turns (to allow internal sensor
        // calibration)
        const auto [microsteps, fullSteps] = getMicrosteps();
        auto fmoveObj = printer_->lookupObject("force_move", nullptr);
        auto* fmove = dynamic_cast<ForceMove*>(fmoveObj.get());
        if (!fmove)
            throw CommandError("force_move object not available");
        MCUStepper* mcuStepper = fmove->lookupStepper(*stepperName_);
        const double stepDist = mcuStepper->getStepDist();
        const double fullStepDist = stepDist * microsteps;
        const double rotationDist = fullSteps * fullStepDist;
        const double alignDist = stepDist * getStepperPhase();
        const double moveTime = 0.010;
        const double moveSpeed = fullStepDist / moveTime;
        auto* th = dynamic_cast<ToolHead*>(
            printer_->lookupObject("toolhead", nullptr).get());
        if (!th)
            throw CommandError("toolhead object not available");
        co_await fmove->manualMove(mcuStepper, -(rotationDist + alignDist),
                          moveSpeed);
        co_await fmove->manualMove(mcuStepper, 2. * rotationDist, moveSpeed);
        co_await fmove->manualMove(mcuStepper, -2. * rotationDist, moveSpeed);
        co_await fmove->manualMove(mcuStepper,
                          .5 * rotationDist - fullStepDist, moveSpeed);
        // Move to each full step position
        std::vector<std::pair<double, double>> times;
        double sampDist = fullStepDist;
        for (int64_t i = 0; i < 2 * fullSteps; ++i) {
            co_await fmove->manualMove(mcuStepper, sampDist, moveSpeed);
            const double startQueryTime =
                th->getLastMoveTime() + 0.050;
            const double endQueryTime = startQueryTime + 0.050;
            times.emplace_back(startQueryTime, endQueryTime);
            th->dwell(0.150);
            if (i == fullSteps - 1) {
                // Reverse direction and test each full step again
                co_await fmove->manualMove(mcuStepper, .5 * rotationDist,
                                  moveSpeed);
                co_await fmove->manualMove(mcuStepper,
                                  -.5 * rotationDist + sampDist,
                                  moveSpeed);
                sampDist = -sampDist;
            }
        }
        co_await fmove->manualMove(mcuStepper, .5 * rotationDist + alignDist,
                          moveSpeed);
        co_await th->waitMovesTask();
        // Finish data collection
        *isFinished = true;
        // Correlate query responses
        CalMap cal;
        size_t step = 0;
        for (const auto& msg : *msgs) {
            auto dataIt = msg.items.find("data");
            if (dataIt == msg.items.end())
                continue;
            const StatusList* data = angleAsList(dataIt->second);
            if (!data)
                continue;
            for (const auto& rowV : data->items) {
                const StatusList* row = angleAsList(rowV);
                if (!row || row->items.size() < 2)
                    continue;
                const double queryTime =
                    angleStatusDouble(row->items[0]);
                const double pos =
                    angleStatusDouble(row->items[1]);
                // Add to step tracking
                while (step < times.size() &&
                       queryTime > times[step].second)
                    ++step;
                if (step < times.size() &&
                    queryTime >= times[step].first)
                    cal[static_cast<int>(step)].push_back(pos);
            }
        }
        if (cal.size() != times.size())
            throw CommandError(
                "Failed calibration - incomplete sensor data");
        CalMap fcal, rcal;
        for (int64_t i = 0; i < fullSteps; ++i)
            fcal[static_cast<int>(i)] = cal[static_cast<int>(i)];
        for (int64_t i = 0; i < fullSteps; ++i)
            rcal[static_cast<int>(fullSteps - i - 1)] =
                cal[static_cast<int>(i + fullSteps)];
        co_return std::make_pair(std::move(fcal), std::move(rcal));
    }

    /// Upstream calc_angles -> (angles, stddev, total_count).
    static std::tuple<std::map<int, double>, double, int64_t>
    calcAngles(const std::map<int, std::vector<double>>& meas)
    {
        int64_t totalCount = 0;
        double totalVariance = 0.;
        std::map<int, double> angles;
        for (const auto& [step, data] : meas) {
            const int64_t count = static_cast<int64_t>(data.size());
            double sum = 0.;
            for (double d : data)
                sum += d;
            const double angleAvg = sum / count;
            angles[step] = angleAvg;
            totalCount += count;
            for (double d : data) {
                const double diff = d - angleAvg;
                totalVariance += diff * diff;
            }
        }
        return {angles,
                std::sqrt(totalVariance / totalCount),
                totalCount};
    }

    Task<void> cmdAngleCalibrate(std::shared_ptr<GcodeCommand> gcmd)
    {
        // Perform calibration movement and capture
        const auto oldCalibration = calibration_;
        calibration_.clear();
        std::pair<std::map<int, std::vector<double>>,
                  std::map<int, std::vector<double>>>
            calMaps;
        try {
            calMaps = co_await doCalibrationMoves();
        }
        catch (...) {
            calibration_ = oldCalibration;
            throw;
        }
        calibration_ = oldCalibration;
        auto& [fcal, rcal] = calMaps;
        // Calculate each step position average and variance
        const auto [microsteps, fullSteps] = getMicrosteps();
        (void)microsteps;
        const auto [fangles, fstd, ftotal] = calcAngles(fcal);
        const auto [rangles, rstd, rtotal] = calcAngles(rcal);
        {
            std::set<double> fset, rset;
            for (const auto& [a, i] : fangles)
                fset.insert(a);
            for (const auto& [a, i] : rangles)
                rset.insert(a);
            if (fset.size() != fangles.size() ||
                rset.size() != rangles.size())
                throw CommandError(
                    "Failed calibration - sensor not updating for each "
                    "step");
        }
        std::map<int, std::vector<double>> merged;
        for (int64_t i = 0; i < fullSteps; ++i) {
            auto v = fcal[static_cast<int>(i)];
            const auto& rv = rcal[static_cast<int>(i)];
            v.insert(v.end(), rv.begin(), rv.end());
            merged[static_cast<int>(i)] = std::move(v);
        }
        auto [angles, stddev, total] = calcAngles(merged);
        gcmd->responder()->respondInfo(std::format(
            "angle: stddev={:.3f} ({:.3f} forward / {:.3f} reverse) in "
            "{} queries",
            stddev, fstd, rstd, total));
        // Order data with lowest/highest magnet position first
        std::vector<double> anglist;
        anglist.reserve(fullSteps);
        for (int64_t i = 0; i < fullSteps; ++i)
            anglist.push_back(
                anglePyFmod(angles[static_cast<int>(i)], 0xffff));
        const double firstAng =
            angles[0] > angles[1]
                ? *std::max_element(anglist.begin(), anglist.end())
                : *std::min_element(anglist.begin(), anglist.end());
        // index of first occurrence, then & ~3
        size_t firstIdx = 0;
        for (size_t i = 0; i < anglist.size(); ++i)
            if (anglist[i] == firstAng) {
                firstIdx = i;
                break;
            }
        const size_t firstPhase =
            static_cast<size_t>(static_cast<int64_t>(firstIdx) & ~3);
        std::rotate(anglist.begin(), anglist.begin() + firstPhase,
                    anglist.end());
        // Save results
        std::string calContents;
        for (size_t i = 0; i < anglist.size(); ++i) {
            if (i % 8 == 0)
                calContents += '\n';
            calContents += std::format("{:.1f}", anglist[i]);
            calContents += ',';
        }
        if (!calContents.empty())
            calContents.pop_back();
        auto cfgObj = printer_->lookupObject("configfile", nullptr);
        auto* configfile = dynamic_cast<PrinterConfig*>(cfgObj.get());
        if (!configfile)
            throw CommandError("configfile object not available");
        configfile->autosave().removeSection(name_);
        configfile->autosave().set(name_, "calibrate", calContents);
        co_return;
    }

    Printer* printer_ = nullptr;
    std::string name_;
    std::optional<std::string> stepperName_;
    std::shared_ptr<PrinterObject> tmcModule_;
    TmcDriver* tmcDriver_ = nullptr;
    MCUStepper* mcuStepper_ = nullptr;
    std::optional<double> mcuPosOffset_;
    double anglePhaseOffset_ = 0.;
    bool calibrationReversed_ = false;
    std::vector<int64_t> calibration_;
    GcodeDispatch* gcode_ = nullptr;
    BatchBulkHelper* batchBulk_ = nullptr;
};

std::optional<double>
AngleCalibration::applyCalibration(std::vector<Sample>& samples)
{
    if (calibration_.empty())
        return std::nullopt;
    const int interpBits = kAngleBits - kCalibrationBits;
    const int64_t interpMask = (int64_t{1} << interpBits) - 1;
    const int64_t interpRound = int64_t{1} << (interpBits - 1);
    for (auto& [sampTime, angle] : samples) {
        (void)sampTime;
        const int64_t bucket = (angle & 0xffff) >> interpBits;
        const int64_t cal1 = calibration_[bucket];
        const int64_t cal2 = calibration_[bucket + 1];
        int64_t adj = (angle & interpMask) * (cal2 - cal1);
        adj = cal1 + angleFloorShift(adj + interpRound, interpBits);
        int64_t angleDiff = (adj - angle) & 0xffff;
        angleDiff -= (angleDiff & 0x8000) << 1;
        int64_t newAngle = angle + angleDiff;
        if (calibrationReversed_)
            newAngle = -newAngle;
        angle = newAngle;
    }
    if (!mcuPosOffset_.has_value()) {
        if (samples.empty())
            return std::nullopt;
        calcMcuPosOffset(samples.front());
        if (!mcuPosOffset_.has_value())
            return std::nullopt;
    }
    // mcu_to_commanded_position(mcu_pos_offset) — upstream accepts a
    // float here; host2's int64 variant would truncate, so compute
    // directly: mcuPos * stepDist - mcuPositionOffset.
    return *mcuPosOffset_ * mcuStepper_->getStepDist() -
           mcuStepper_->mcuPositionOffset();
}

// ---------------------------------------------------------------------------
// Sensor helpers (upstream HelperA1333 / HelperAS5047D / HelperTLE5012B /
// HelperMT6816 / HelperMT6826S)
// ---------------------------------------------------------------------------

/// Common sensor-helper interface.  SPI transfers are Tasks because
/// McuSpi::spiTransfer is asynchronous.
class AngleSensorHelper {
public:
    virtual ~AngleSensorHelper() = default;
    virtual double staticDelay() const = 0;
    virtual bool isTcodeAbsolute() const { return false; }
    /// Upstream get_tcode_params -> (last_chip_mcu_clock, last_chip_clock,
    /// chip_freq).
    virtual std::tuple<int64_t, int64_t, double> tcodeParams() const
    {
        return {0, 0, 0.};
    }
    /// Upstream start().
    virtual Task<void> start() = 0;
    /// Upstream update_clock (TLE5012B only).
    virtual Task<void> updateClock() { co_return; }
    /// Upstream last_temperature attribute (all helpers carry it).
    std::optional<double> temperature() const { return lastTemperature_; }
    void setLastTemperature(std::optional<double> t)
    {
        lastTemperature_ = t;
    }

protected:
    std::optional<double> lastTemperature_;
};

class HelperA1333 : public AngleSensorHelper {
public:
    HelperA1333(ConfigWrapper&, std::shared_ptr<McuSpi> spi, int)
        : spi_(std::move(spi))
    {
    }
    double staticDelay() const override { return .000001; }
    Task<void> start() override
    {
        // Setup for angle query
        co_await spi_->spiTransfer({0x32, 0x00});
    }

private:
    std::shared_ptr<McuSpi> spi_;
};

class HelperAS5047D : public AngleSensorHelper {
public:
    static constexpr int kSpiMode = 1;
    static constexpr int kSpiSpeed =
        static_cast<int>(1. / .000000350); // 2857142
    HelperAS5047D(ConfigWrapper&, std::shared_ptr<McuSpi> spi, int)
        : spi_(std::move(spi))
    {
    }
    double staticDelay() const override { return .000100; }
    Task<void> start() override
    {
        // Clear any errors from device
        co_await spi_->spiTransfer({0xff, 0xfc}); // Read DIAAGC
        co_await spi_->spiTransfer({0x40, 0x01}); // Read ERRFL
        co_await spi_->spiTransfer({0xc0, 0x00}); // Read NOP
    }

private:
    std::shared_ptr<McuSpi> spi_;
};

class HelperTLE5012B : public AngleSensorHelper {
public:
    static constexpr int kSpiMode = 1;
    static constexpr int kSpiSpeed = 4000000;

    HelperTLE5012B(ConfigWrapper& config,
                   std::shared_ptr<McuSpi> spi, int oid)
        : printer_(config.getPrinter()), spi_(std::move(spi)), oid_(oid)
    {
        isTcodeAbsolute_ = true;
        mcu_ = &spi_->getMcu();
        mcu_->registerConfigCallback([this] { buildConfig(); });
        chipFreq_ = 0.;
        lastChipMcuClock_ = lastChipClock_ = 0;
        const std::string name = angleLastWord(config.getName());
        gcode_ = advLookupGcode(*printer_);
        if (gcode_) {
            gcode_->registerMuxCommand(
                "ANGLE_DEBUG_READ", "CHIP", name,
                [this](GcodeCommand& gcmd) {
                    auto durable = advDurableGcmd(*gcode_, gcmd);
                    const std::string cmdName = gcmd.command();
                    angleSchedule(
                        *printer_,
                        advRunGuarded(cmdDebugRead(durable), *printer_,
                                      *gcode_, cmdName));
                },
                "Query low-level angle sensor register");
            gcode_->registerMuxCommand(
                "ANGLE_DEBUG_WRITE", "CHIP", name,
                [this](GcodeCommand& gcmd) {
                    auto durable = advDurableGcmd(*gcode_, gcmd);
                    const std::string cmdName = gcmd.command();
                    angleSchedule(
                        *printer_,
                        advRunGuarded(cmdDebugWrite(durable), *printer_,
                                      *gcode_, cmdName));
                },
                "Set low-level angle sensor register");
        }
    }

    bool isTcodeAbsolute() const override { return isTcodeAbsolute_; }
    /// Upstream HelperTLE5012B has no get_static_delay — it is never
    /// called on the tcode-absolute path in _extract_samples.
    double staticDelay() const override { return 0.; }
    std::tuple<int64_t, int64_t, double> tcodeParams() const override
    {
        return {lastChipMcuClock_, lastChipClock_, chipFreq_};
    }

private:
    void buildConfig()
    {
        const uint32_t cmdqueue = spi_->getCommandQueue();
        spiAngleTransferCmd_ = mcu_->lookupQueryCommand(
            "spi_angle_transfer oid=%c data=%*s",
            "spi_angle_transfer_response oid=%c clock=%u response=%*s",
            static_cast<uint8_t>(oid_), cmdqueue);
    }

    static uint8_t calcCrc(const std::vector<uint8_t>& data)
    {
        uint8_t crc = 0xff;
        for (uint8_t d : data) {
            crc ^= d;
            for (int i = 0; i < 8; ++i) {
                if (crc & 0x80)
                    crc = static_cast<uint8_t>((crc << 1) ^ 0x1d);
                else
                    crc = static_cast<uint8_t>(crc << 1);
            }
        }
        return static_cast<uint8_t>(~crc);
    }

    Task<ResponseParams> sendSpi(const std::vector<uint8_t>& msg)
    {
        ResponseParams params;
        for (int retry = 0; retry < 5; ++retry) {
            if (msg[0] & 0x04) {
                // GCC 11 ICEs when an initializer_list of class-type
                // elements is materialized inside a co_await expression
                // — hoist it out.
                const std::vector<protocol::ParamValue> args{
                    anglePi(oid_), anglePb(msg)};
                params = co_await spiAngleTransferCmd_->send(args);
            }
            else {
                params = co_await spi_->spiTransfer(msg);
            }
            const std::string& resp =
                angleRespBytes(params, "response");
            // crc over msg[:2] + resp[2:-2] compared to resp[-1]
            std::vector<uint8_t> crcData;
            crcData.push_back(msg[0]);
            crcData.push_back(msg.size() > 1 ? msg[1] : 0);
            const size_t end =
                resp.size() >= 2 ? resp.size() - 2 : 0;
            for (size_t i = 2; i < end; ++i)
                crcData.push_back(static_cast<uint8_t>(resp[i]));
            const uint8_t crc = calcCrc(crcData);
            const uint8_t respCrc =
                resp.empty() ? 0 : static_cast<uint8_t>(resp.back());
            if (crc == respCrc)
                co_return params;
        }
        throw CommandError("Unable to query tle5012b chip");
    }

    Task<int64_t> readReg(int reg)
    {
        uint32_t cw = 0x8000 | ((reg & 0x3f) << 4) | 0x01;
        if (reg >= 0x05 && reg <= 0x11)
            cw |= 0x5000;
        const std::vector<uint8_t> msg = {
            static_cast<uint8_t>(cw >> 8),
            static_cast<uint8_t>(cw & 0xff), 0, 0, 0, 0};
        const ResponseParams params = co_await sendSpi(msg);
        const std::string& resp = angleRespBytes(params, "response");
        co_return (static_cast<int64_t>(angleByte(resp, 2)) << 8) |
                   angleByte(resp, 3);
    }

    Task<void> writeReg(int reg, int64_t val)
    {
        uint32_t cw = ((reg & 0x3f) << 4) | 0x01;
        if (reg >= 0x05 && reg <= 0x11)
            cw |= 0x5000;
        const std::vector<uint8_t> msg = {
            static_cast<uint8_t>(cw >> 8),
            static_cast<uint8_t>(cw & 0xff),
            static_cast<uint8_t>((val >> 8) & 0xff),
            static_cast<uint8_t>(val & 0xff), 0, 0};
        for (int retry = 0; retry < 5; ++retry) {
            co_await sendSpi(msg);
            const int64_t rval = co_await readReg(reg);
            if (rval == val)
                co_return;
        }
        throw CommandError("Unable to write to tle5012b chip");
    }

    Task<void> maskReg(int reg, uint32_t off, uint32_t on)
    {
        const int64_t rval = co_await readReg(reg);
        co_await writeReg(reg,
                          static_cast<int64_t>((rval & ~off) | on));
    }

    /// Upstream _query_clock -> (mcu_clock, chip_clock).
    Task<std::pair<int64_t, int64_t>> queryClock()
    {
        // Read frame counter (and normalize to a 16bit counter)
        const std::vector<uint8_t> msg = {0x84, 0x42, 0, 0, 0, 0, 0, 0};
        const ResponseParams params = co_await sendSpi(msg);
        const std::string& resp = angleRespBytes(params, "response");
        const int64_t mcuClock =
            mcu_->clock32ToClock64(
                static_cast<uint32_t>(angleParamInt(params, "clock")));
        const int64_t chipClock =
            (static_cast<int64_t>(angleByte(resp, 2) & 0x7e) << 9) |
            (static_cast<int64_t>(angleByte(resp, 4) & 0x3e) << 4);
        // Calculate temperature
        const int64_t temper =
            static_cast<int64_t>(angleByte(resp, 5)) -
            (static_cast<int64_t>(angleByte(resp, 4) & 0x01) << 8);
        lastTemperature_ =
            (static_cast<double>(temper) + 152) / 2.776;
        co_return std::make_pair(mcuClock, chipClock);
    }

    Task<void> updateClock() override
    {
        const auto [mcuClock, chipClock] = co_await queryClock();
        const double mdiff =
            static_cast<double>(mcuClock - lastChipMcuClock_);
        const int64_t chipMclock =
            lastChipClock_ + anglePyInt(mdiff * chipFreq_ + .5);
        int64_t cdiff = (chipClock - chipMclock) & 0xffff;
        cdiff -= (cdiff & 0x8000) << 1;
        const int64_t newChipClock = chipMclock + cdiff;
        chipFreq_ =
            static_cast<double>(newChipClock - lastChipClock_) / mdiff;
        lastChipClock_ = newChipClock;
        lastChipMcuClock_ = mcuClock;
    }

    Task<void> start() override
    {
        // Clear any errors from device
        co_await readReg(0x00); // Read STAT
        // Initialize chip (so different chip variants work the same way)
        co_await maskReg(0x06, 0xc003, 0x4000); // MOD1: 42.7us, IIF off
        co_await maskReg(0x08, 0x0007, 0x0001); // MOD2: autocal=1
        co_await maskReg(0x0e, 0x0003, 0x0000); // MOD4: IIF mode
        // Setup starting clock values
        const auto [mcuClock, chipClock] = co_await queryClock();
        lastChipClock_ = chipClock;
        lastChipMcuClock_ = mcuClock;
        chipFreq_ = static_cast<double>(int64_t{1} << 5) /
                    static_cast<double>(
                        mcu_->secondsToClock(1. / 750000.));
        co_await updateClock();
    }

    Task<void> cmdDebugRead(std::shared_ptr<GcodeCommand> gcmd)
    {
        const int64_t reg =
            angleGcmdIntBase0(*gcmd, "REG", 0, 0x30);
        const int64_t val = co_await readReg(static_cast<int>(reg));
        gcmd->responder()->respondInfo(std::format(
            "ANGLE REG[0x{:02x}] = 0x{:04x}", reg, val));
        co_return;
    }

    Task<void> cmdDebugWrite(std::shared_ptr<GcodeCommand> gcmd)
    {
        const int64_t reg =
            angleGcmdIntBase0(*gcmd, "REG", 0, 0x30);
        const int64_t val =
            angleGcmdIntBase0(*gcmd, "VAL", 0, 0xffff);
        co_await writeReg(static_cast<int>(reg), val);
        co_return;
    }

    Printer* printer_ = nullptr;
    std::shared_ptr<McuSpi> spi_;
    int oid_ = 0;
    bool isTcodeAbsolute_ = false;
    Mcu* mcu_ = nullptr;
    std::optional<McuQueryCommand> spiAngleTransferCmd_;
    int64_t lastChipMcuClock_ = 0, lastChipClock_ = 0;
    double chipFreq_ = 0.;
    GcodeDispatch* gcode_ = nullptr;
};

class HelperMT6816 : public AngleSensorHelper {
public:
    static constexpr int kSpiMode = 3;
    static constexpr int kSpiSpeed = 10000000;

    HelperMT6816(ConfigWrapper& config, std::shared_ptr<McuSpi> spi,
                 int oid)
        : printer_(config.getPrinter()), spi_(std::move(spi)), oid_(oid)
    {
        mcu_ = &spi_->getMcu();
        mcu_->registerConfigCallback([this] { buildConfig(); });
        const std::string name = angleLastWord(config.getName());
        gcode_ = advLookupGcode(*printer_);
        if (gcode_) {
            gcode_->registerMuxCommand(
                "ANGLE_DEBUG_READ", "CHIP", name,
                [this](GcodeCommand& gcmd) {
                    auto durable = advDurableGcmd(*gcode_, gcmd);
                    const std::string cmdName = gcmd.command();
                    angleSchedule(
                        *printer_,
                        advRunGuarded(cmdDebugRead(durable), *printer_,
                                      *gcode_, cmdName));
                },
                "Query low-level angle sensor register");
        }
    }

    double staticDelay() const override { return .000001; }

private:
    void buildConfig()
    {
        const uint32_t cmdqueue = spi_->getCommandQueue();
        // Upstream builds spi_angle_transfer but _send_spi never uses it
        // for this chip — kept for parity.
        spiAngleTransferCmd_ = mcu_->lookupQueryCommand(
            "spi_angle_transfer oid=%c data=%*s",
            "spi_angle_transfer_response oid=%c clock=%u response=%*s",
            static_cast<uint8_t>(oid_), cmdqueue);
        (void)spiAngleTransferCmd_;
    }

    Task<ResponseParams> sendSpi(const std::vector<uint8_t>& msg)
    {
        co_return co_await spi_->spiTransfer(msg);
    }

    Task<int64_t> readReg(int reg)
    {
        const std::vector<uint8_t> msg = {
            static_cast<uint8_t>(reg), 0, 0};
        const ResponseParams params = co_await sendSpi(msg);
        const std::string& resp = angleRespBytes(params, "response");
        co_return (static_cast<int64_t>(angleByte(resp, 1)) << 8) |
                   angleByte(resp, 2);
    }

    Task<void> start() override { co_return; }

    Task<void> cmdDebugRead(std::shared_ptr<GcodeCommand> gcmd)
    {
        (void)gcmd;
        const int reg = 0x83;
        const int64_t val = co_await readReg(reg);
        gcmd->responder()->respondInfo(std::format(
            "ANGLE REG[0x{:02x}] = 0x{:04x}", reg, val));
        const int64_t angle = val >> 2;
        // bin(val >> 1).count("1") % 2 — parity of bits 1..15
        int parity = 0;
        for (int64_t b = val >> 1; b; b >>= 1)
            parity ^= static_cast<int>(b & 1);
        gcmd->responder()->respondInfo(
            std::format("Angle {} ~ {:.2f}", angle,
                        angle * 360. / (1 << 14)));
        gcmd->responder()->respondInfo(
            std::format("No Mag: {}", (val >> 1) & 0x1));
        gcmd->responder()->respondInfo(
            std::format("Parity: {} == {}", parity, val & 0x1));
        co_return;
    }

    Printer* printer_ = nullptr;
    std::shared_ptr<McuSpi> spi_;
    int oid_ = 0;
    Mcu* mcu_ = nullptr;
    std::optional<McuQueryCommand> spiAngleTransferCmd_;
    GcodeDispatch* gcode_ = nullptr;
};

class HelperMT6826S : public AngleSensorHelper {
public:
    static constexpr int kSpiMode = 3;
    static constexpr int kSpiSpeed = 10000000;

    HelperMT6826S(ConfigWrapper& config, std::shared_ptr<McuSpi> spi,
                  int oid)
        : printer_(config.getPrinter()),
          stepperName_(config.getOr("stepper", std::nullopt, true)),
          spi_(std::move(spi)),
          oid_(oid)
    {
        mcu_ = &spi_->getMcu();
        mcu_->registerConfigCallback([this] { buildConfig(); });
        const std::string name = angleLastWord(config.getName());
        gcode_ = advLookupGcode(*printer_);
        if (gcode_) {
            gcode_->registerMuxCommand(
                "ANGLE_DEBUG_READ", "CHIP", name,
                [this](GcodeCommand& gcmd) {
                    auto durable = advDurableGcmd(*gcode_, gcmd);
                    const std::string cmdName = gcmd.command();
                    angleSchedule(
                        *printer_,
                        advRunGuarded(cmdDebugRead(durable), *printer_,
                                      *gcode_, cmdName));
                },
                "Query low-level angle sensor register");
            gcode_->registerMuxCommand(
                "ANGLE_CHIP_CALIBRATE", "CHIP", name,
                [this](GcodeCommand& gcmd) {
                    auto durable = advDurableGcmd(*gcode_, gcmd);
                    const std::string cmdName = gcmd.command();
                    angleSchedule(
                        *printer_,
                        advRunGuarded(cmdChipCalibrate(durable),
                                      *printer_, *gcode_, cmdName));
                },
                "Run MT6826s calibration sequence");
        }
    }

    double staticDelay() const override { return .00001; }

private:
    void buildConfig()
    {
        const uint32_t cmdqueue = spi_->getCommandQueue();
        spiAngleTransferCmd_ = mcu_->lookupQueryCommand(
            "spi_angle_transfer oid=%c data=%*s",
            "spi_angle_transfer_response oid=%c clock=%u response=%*s",
            static_cast<uint8_t>(oid_), cmdqueue);
        (void)spiAngleTransferCmd_;
    }

    Task<ResponseParams> sendSpi(const std::vector<uint8_t>& msg)
    {
        co_return co_await spi_->spiTransfer(msg);
    }

    Task<int64_t> readReg(int reg)
    {
        reg = 0x3000 | reg;
        const std::vector<uint8_t> msg = {
            static_cast<uint8_t>(reg >> 8),
            static_cast<uint8_t>(reg & 0xff), 0};
        const ResponseParams params = co_await sendSpi(msg);
        const std::string& resp = angleRespBytes(params, "response");
        co_return angleByte(resp, 2);
    }

    Task<void> writeReg(int reg, int data)
    {
        reg = 0x6000 | reg;
        const std::vector<uint8_t> msg = {
            static_cast<uint8_t>(reg >> 8),
            static_cast<uint8_t>(reg & 0xff),
            static_cast<uint8_t>(data)};
        co_await sendSpi(msg);
    }

    static uint8_t crc8(const std::vector<uint8_t>& data)
    {
        constexpr uint8_t polynomial = 0x07;
        uint8_t crc = 0x00;
        for (uint8_t byte : data) {
            crc ^= byte;
            for (int i = 0; i < 8; ++i) {
                if (crc & 0x80)
                    crc = static_cast<uint8_t>((crc << 1) ^ polynomial);
                else
                    crc = static_cast<uint8_t>(crc << 1);
            }
        }
        return crc;
    }

    /// Upstream _read_angle -> (angle, status, crc, crc_computed).
    Task<std::tuple<int64_t, int64_t, int64_t, int64_t>>
    readAngle(int reg)
    {
        reg = 0x3000 | reg;
        const std::vector<uint8_t> msg = {
            static_cast<uint8_t>(reg >> 8),
            static_cast<uint8_t>(reg & 0xff), 0, 0, 0, 0};
        const ResponseParams params = co_await sendSpi(msg);
        const std::string& resp = angleRespBytes(params, "response");
        const int64_t angle =
            (static_cast<int64_t>(angleByte(resp, 2)) << 7) |
            (angleByte(resp, 3) >> 1);
        const int64_t status = angleByte(resp, 4);
        const uint8_t crcComputed =
            crc8({angleByte(resp, 2), angleByte(resp, 3),
                  angleByte(resp, 4)});
        co_return std::make_tuple(angle, status, angleByte(resp, 5),
                                  static_cast<int64_t>(crcComputed));
    }

    Task<void> start() override
    {
        const int64_t val = co_await readReg(0x00d);
        // Set histeresis to 0.003 degree
        co_await writeReg(0x00d, (val & 0xf8) | 0x5);
    }

    static const char* statusName(int code)
    {
        switch (code) {
        case 0: return "No Calibration";
        case 1: return "Running Calibration";
        case 2: return "Calibration Failed";
        case 3: return "Calibration Successful";
        default: return "Unknown";
        }
    }

    Task<void> cmdChipCalibrate(std::shared_ptr<GcodeCommand> gcmd)
    {
        // Upstream looks up the stepper before the None check (a None
        // stepper fails inside lookup_stepper upstream as well).
        auto fmoveObj = printer_->lookupObject("force_move", nullptr);
        auto* fmove = dynamic_cast<ForceMove*>(fmoveObj.get());
        if (!fmove)
            throw CommandError("force_move object not available");
        if (!stepperName_.has_value())
            throw CommandError("stepper not defined");
        MCUStepper* mcuStepper =
            fmove->lookupStepper(*stepperName_);
        gcmd->responder()->respondInfo(
            "MT6826S Run calibration sequence");
        gcmd->responder()->respondInfo(
            "Motor will do 18+ rotations - ensure pulley is "
            "disconnected");
        const int64_t regE = co_await readReg(0x00e);
        const int reqFreq = static_cast<int>((regE >> 4) & 0x7);
        // Minimal calibration speed
        const double rpm = (3200 >> reqFreq) + 1;
        const double rps = rpm / 60.;
        const auto [microsteps, fullSteps] =
            angleGetMicrosteps(*printer_, *stepperName_);
        const double stepDist = mcuStepper->getStepDist();
        const double fullStepDist = stepDist * microsteps;
        const double rotationDist = fullSteps * fullStepDist;
        const double speed = rps * rotationDist;
        co_await fmove->manualMove(mcuStepper, 2 * rotationDist, speed);
        co_await writeReg(0x155, 0x5e);
        co_await fmove->manualMove(mcuStepper, 20 * rotationDist, speed);
        int64_t val = co_await readReg(0x113);
        int code = static_cast<int>(val >> 6);
        gcmd->responder()->respondInfo(
            std::format("Status: {}", statusName(code)));
        while (code == 1) {
            co_await fmove->manualMove(mcuStepper, 5 * rotationDist, speed);
            val = co_await readReg(0x113);
            code = static_cast<int>(val >> 6);
            gcmd->responder()->respondInfo(
                std::format("Status: {}", statusName(code)));
        }
        if (code == 2)
            gcmd->responder()->respondInfo("Calibration failed");
        if (code == 3)
            gcmd->responder()->respondInfo(
                "Calibration success, please poweroff sensor");
        co_return;
    }

    Task<void> cmdDebugRead(std::shared_ptr<GcodeCommand> gcmd)
    {
        const int64_t reg =
            angleGcmdIntBase0(*gcmd, "REG", 0, 0x155);
        if (reg == 0x003) {
            const auto [angle, status, crc1, crc2] =
                co_await readAngle(0x003);
            gcmd->responder()->respondInfo(std::format(
                "ANGLE REG[0x003] = 0x{:02x}", angle >> 7));
            gcmd->responder()->respondInfo(std::format(
                "ANGLE REG[0x004] = 0x{:02x}", (angle << 1) & 0xff));
            gcmd->responder()->respondInfo(std::format(
                "Angle {} ~ {:.2f}", angle,
                angle * 360. / (1 << 15)));
            gcmd->responder()->respondInfo(std::format(
                "Weak Mag: {}", (status >> 1) & 0x1));
            gcmd->responder()->respondInfo(std::format(
                "Under Voltage: {}", (status >> 2) & 0x1));
            gcmd->responder()->respondInfo(std::format(
                "CRC: 0x{:02x} == 0x{:02x}", crc1, crc2));
        }
        else if (reg == 0x00e) {
            const int64_t val = co_await readReg(0x00e);
            gcmd->responder()->respondInfo(
                std::format("GPIO_DS = {}", val >> 7));
            gcmd->responder()->respondInfo(
                std::format("AUTOCAL_FREQ = {}", (val >> 4) & 0x7));
        }
        else if (reg == 0x113) {
            const int64_t val = co_await readReg(0x113);
            gcmd->responder()->respondInfo(
                std::format("Status: {}",
                            statusName(static_cast<int>(val >> 6))));
        }
        else {
            const int64_t val = co_await readReg(static_cast<int>(reg));
            gcmd->responder()->respondInfo(std::format(
                "REG[0x{:04x}] = 0x{:02x}", reg, val));
        }
        co_return;
    }

    Printer* printer_ = nullptr;
    std::optional<std::string> stepperName_;
    std::shared_ptr<McuSpi> spi_;
    int oid_ = 0;
    Mcu* mcu_ = nullptr;
    std::optional<McuQueryCommand> spiAngleTransferCmd_;
    GcodeDispatch* gcode_ = nullptr;
};

// ---------------------------------------------------------------------------
// Angle (upstream angle.Angle)
// ---------------------------------------------------------------------------

class Angle : public PrinterObject {
public:
    explicit Angle(ConfigWrapper& config)
        : PrinterObject(config.getPrinter()),
          printer_(config.getPrinter()),
          samplePeriod_(config.getFloatOr(
              "sample_period", kSamplePeriod, std::nullopt, std::nullopt,
              std::nullopt, 0., true).value_or(kSamplePeriod)),
          calibration_(config)
    {
        startClock_ = timeShift_ = sampleTicks_ = 0;
        lastSequence_ = lastAngle_ = 0;
        // Sensor type
        const std::string sensorType = config.get("sensor_type");
        int spiMode = 0, spiSpeed = 0;
        if (sensorType == "a1333") {
            spiMode = 3;
            spiSpeed = 10000000;
        }
        else if (sensorType == "as5047d") {
            spiMode = HelperAS5047D::kSpiMode;
            spiSpeed = HelperAS5047D::kSpiSpeed;
        }
        else if (sensorType == "tle5012b") {
            spiMode = HelperTLE5012B::kSpiMode;
            spiSpeed = HelperTLE5012B::kSpiSpeed;
        }
        else if (sensorType == "mt6816") {
            spiMode = HelperMT6816::kSpiMode;
            spiSpeed = HelperMT6816::kSpiSpeed;
        }
        else if (sensorType == "mt6826s") {
            spiMode = HelperMT6826S::kSpiMode;
            spiSpeed = HelperMT6826S::kSpiSpeed;
        }
        else {
            throw ConfigError("Invalid value for 'sensor_type' option "
                              "in section '" +
                              config.getName() + "'");
        }
        // Upstream getchoice validates against the known set — mirror the
        // error text style used elsewhere.
        spi_ = mcuSpiFromConfig(config, spiMode, "cs_pin", spiSpeed);
        mcu_ = &spi_->getMcu();
        oid_ = mcu_->createOid();
        // Sensor helper
        if (sensorType == "a1333")
            sensorHelper_ =
                std::make_unique<HelperA1333>(config, spi_, oid_);
        else if (sensorType == "as5047d")
            sensorHelper_ =
                std::make_unique<HelperAS5047D>(config, spi_, oid_);
        else if (sensorType == "tle5012b")
            sensorHelper_ =
                std::make_unique<HelperTLE5012B>(config, spi_, oid_);
        else if (sensorType == "mt6816")
            sensorHelper_ =
                std::make_unique<HelperMT6816>(config, spi_, oid_);
        else
            sensorHelper_ =
                std::make_unique<HelperMT6826S>(config, spi_, oid_);
        // Setup mcu sensor_spi_angle bulk query code
        mcu_->addConfigCmd(std::format(
            "config_spi_angle oid={} spi_oid={} spi_angle_type={}", oid_,
            spi_->getOid(), sensorType));
        mcu_->addConfigCmd(std::format(
            "query_spi_angle oid={} clock=0 rest_ticks=0 time_shift=0",
            oid_),
            false, true);
        mcu_->registerConfigCallback([this] { buildConfig(); });
        bulkQueue_ = std::make_unique<BulkDataQueue>(
            *mcu_, kSensorBulkFmt, static_cast<uint8_t>(oid_));
        // Process messages in batches
        batchBulk_ = std::make_unique<BatchBulkHelper>(
            *printer_,
            [this](double eventtime) { return processBatch(eventtime); },
            [this] { return startMeasurements(); },
            [this] { return finishMeasurements(); }, kBatchUpdates);
        name_ = angleSecondWord(config.getName());
        calibration_.setBatchBulk(batchBulk_.get());
        StatusList header;
        header.items.push_back(statusString("time"));
        header.items.push_back(statusString("angle"));
        StatusMap apiResp;
        apiResp.items["header"] = statusArray(std::move(header));
        batchBulk_->addMuxEndpoint("angle/dump_angle", "sensor", name_,
                                   std::move(apiResp));
    }

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double /*eventtime*/) override
    {
        StatusMap out;
        if (sensorHelper_)
            out.items["temperature"] =
                sensorHelper_->temperature().has_value()
                    ? statusDouble(*sensorHelper_->temperature())
                    : statusNull();
        else
            out.items["temperature"] = statusNull();
        return out;
    }

private:
    void buildConfig()
    {
        const double freq = static_cast<double>(mcu_->secondsToClock(1.));
        while (static_cast<double>(kTcodeError << timeShift_) / freq <
               0.002)
            ++timeShift_;
        const uint32_t cmdqueue = spi_->getCommandQueue();
        querySpiAngleCmd_ = mcu_->lookupCommand(
            std::format(
                "query_spi_angle oid=%c clock=%u rest_ticks=%u "
                "time_shift=%c",
                oid_, 0u, 0u, timeShift_),
            cmdqueue);
    }

    /// Upstream _extract_samples.
    std::pair<std::vector<AngleCalibration::Sample>, int>
    extractSamples(const std::vector<ResponseParams>& rawSamples)
    {
        // Load variables to optimize inner loop below
        const int64_t sampleTicks = sampleTicks_;
        const int64_t startClock = startClock_;
        const bool isTcodeAbsolute =
            sensorHelper_->isTcodeAbsolute();
        int64_t lastChipMcuClock = 0, lastChipClock = 0;
        double chipFreq = 0., invChipFreq = 0.;
        if (isTcodeAbsolute) {
            const auto [lmc, lclk, freq] =
                sensorHelper_->tcodeParams();
            lastChipMcuClock = lmc;
            lastChipClock = lclk;
            chipFreq = freq;
            invChipFreq = 1. / chipFreq;
        }
        const int timeShift = timeShift_;
        const double staticDelay = sensorHelper_->staticDelay();
        int errorCount = 0;
        std::vector<AngleCalibration::Sample> samples;
        samples.reserve(rawSamples.size() * kSamplesPerBlock);
        // Upstream last_sequence is an unbounded accumulator — only the
        // per-message diff is masked to 16 bits.
        int64_t lastSequence = lastSequence_;
        int64_t lastAngle = lastAngle_;
        for (const auto& params : rawSamples) {
            const int64_t seqRaw = angleParamInt(params, "sequence");
            const int64_t seqDiff = (seqRaw - lastSequence) & 0xffff;
            lastSequence += seqDiff;
            const int64_t sampCount =
                lastSequence *
                static_cast<int64_t>(kSamplesPerBlock);
            const int64_t msgMclock =
                startClock + sampCount * sampleTicks;
            const std::string& d = angleRespBytes(params, "data");
            const size_t nSamples = d.size() / kBytesPerSample;
            for (size_t i = 0; i < nSamples; ++i) {
                const uint8_t tcode =
                    angleByte(d, i * kBytesPerSample);
                if (tcode == kTcodeError) {
                    ++errorCount;
                    continue;
                }
                const int64_t rawAngle =
                    static_cast<int64_t>(angleByte(
                                            d, i * kBytesPerSample + 1)) |
                    (static_cast<int64_t>(
                         angleByte(d, i * kBytesPerSample + 2))
                     << 8);
                int64_t angleDiff = (rawAngle - lastAngle) & 0xffff;
                angleDiff -= (angleDiff & 0x8000) << 1;
                lastAngle += angleDiff;
                const int64_t mclock =
                    msgMclock +
                    static_cast<int64_t>(i) * sampleTicks;
                int64_t sclock;
                if (isTcodeAbsolute) {
                    // tcode is tle5012b frame counter
                    const double mdiff =
                        static_cast<double>(mclock - lastChipMcuClock);
                    const int64_t chipMclock =
                        lastChipClock +
                        anglePyInt(mdiff * chipFreq + .5);
                    int64_t cdiff =
                        ((static_cast<int64_t>(tcode) << 10) -
                         chipMclock) &
                        0xffff;
                    cdiff -= (cdiff & 0x8000) << 1;
                    sclock = mclock +
                             anglePyInt(
                                 (cdiff - 0x800) * invChipFreq);
                }
                else {
                    // tcode is mcu clock offset shifted by time_shift
                    sclock = mclock +
                             (static_cast<int64_t>(tcode)
                              << timeShift);
                }
                const double ptime =
                    angleRound6(mcu_->clockToPrintTime(sclock) -
                                static_cast<double>(staticDelay));
                samples.emplace_back(ptime, lastAngle);
            }
        }
        lastSequence_ = lastSequence;
        lastAngle_ = lastAngle;
        return {std::move(samples), errorCount};
    }

    /// Upstream _is_measuring.
    bool isMeasuring() const { return startClock_ != 0; }

    Task<void> startMeasurements()
    {
        printer_->log(std::format("Starting angle '{}' measurements",
                                  name_));
        co_await sensorHelper_->start();
        // Start bulk reading
        bulkQueue_->clearQueue();
        lastSequence_ = 0;
        const double systime = printer_->reactor().monotonic();
        const double printTime =
            mcu_->estimatedPrintTime(systime) + kMinMsgTime;
        startClock_ = mcu_->printTimeToClock(printTime);
        const int64_t restTicks =
            mcu_->secondsToClock(samplePeriod_);
        sampleTicks_ = restTicks;
        querySpiAngleCmd_->send(
            {anglePi(oid_), anglePi(startClock_), anglePi(restTicks),
             anglePi(timeShift_)},
            0, startClock_);
        co_return;
    }

    Task<void> finishMeasurements()
    {
        // Halt bulk reading
        querySpiAngleCmd_->sendWaitAck(
            {anglePi(oid_), anglePi(0), anglePi(0), anglePi(0)});
        bulkQueue_->clearQueue();
        sensorHelper_->setLastTemperature(std::nullopt);
        printer_->log(std::format("Stopped angle '{}' measurements",
                                  name_));
        co_return;
    }

    Task<StatusMap> processBatch(double /*eventtime*/)
    {
        if (sensorHelper_->isTcodeAbsolute())
            co_await sensorHelper_->updateClock();
        auto rawSamples = bulkQueue_->pullQueue();
        if (rawSamples.empty())
            co_return StatusMap{};
        auto [samples, errorCount] = extractSamples(rawSamples);
        if (samples.empty())
            co_return StatusMap{};
        const std::optional<double> offset =
            calibration_.applyCalibration(samples);
        StatusMap res;
        StatusList data;
        data.items.reserve(samples.size());
        for (const auto& [t, angle] : samples) {
            StatusList row;
            row.items.push_back(statusDouble(t));
            row.items.push_back(statusInt(angle));
            data.items.push_back(statusArray(std::move(row)));
        }
        res.items["data"] = statusArray(std::move(data));
        res.items["errors"] = statusInt(errorCount);
        res.items["position_offset"] =
            offset.has_value() ? statusDouble(*offset) : statusNull();
        co_return res;
    }

    Printer* printer_ = nullptr;
    double samplePeriod_ = kSamplePeriod;
    AngleCalibration calibration_;
    int64_t startClock_ = 0, timeShift_ = 0, sampleTicks_ = 0;
    int64_t lastSequence_ = 0, lastAngle_ = 0;
    std::shared_ptr<McuSpi> spi_;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::unique_ptr<AngleSensorHelper> sensorHelper_;
    std::optional<McuCommand> querySpiAngleCmd_;
    std::unique_ptr<BulkDataQueue> bulkQueue_;
    std::unique_ptr<BatchBulkHelper> batchBulk_;
    std::string name_;
};

std::shared_ptr<PrinterObject> angleFactory(ConfigWrapper& config)
{
    // Upstream load_config_prefix -> Angle(config).
    return std::make_shared<Angle>(config);
}

} // namespace

void registerAngleModules(ModuleRegistry& registry)
{
    // Upstream angle.py — load_config_prefix only.
    registry.registerModule("angle", ModuleKind::PrefixRequired,
                            angleFactory);
}

} // namespace tether::klipper::host
