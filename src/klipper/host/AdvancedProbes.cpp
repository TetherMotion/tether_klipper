// SPDX-License-Identifier: Apache-2.0 OR MIT
// AdvancedProbes.cpp — master ports of klippy/extras probe modules
// (KLIPPY-065, pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb):
//
//   - generic probe-session helpers (probe.py generic forms)
//   - bltouch.py   -> BLTouchProbe / PrinterBLTouch
//   - smart_effector.py -> SmartEffectorProbe / PrinterSmartEffector
//
// Coroutine mapping follows Probe.cpp: gcode command bodies that need to
// co_await run as reactor Tasks on a durable GcodeCommand.

#include "tether/klipper/host/AdvancedProbes.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <format>
#include <optional>
#include <stdexcept>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/McuDigitalOut.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/McuPwm.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

// ---------------------------------------------------------------------------
// Local copies of the file-local Probe.cpp helpers.
// ---------------------------------------------------------------------------

ToolHead* lookupToolHeadL(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead", nullptr);
    return obj ? dynamic_cast<ToolHead*>(obj.get()) : nullptr;
}

GcodeDispatch* lookupGcodeL(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

PrinterHoming* lookupHomingL(Printer& printer)
{
    auto obj = printer.lookupObject("homing", nullptr);
    return obj ? dynamic_cast<PrinterHoming*>(obj.get()) : nullptr;
}

std::vector<std::optional<double>> toMoveCoordL(const Coord& pos)
{
    std::vector<std::optional<double>> out;
    out.reserve(pos.size());
    for (double v : pos)
        out.push_back(v);
    return out;
}

bool coord3EqualL(const Coord& a, const Coord& b)
{
    const size_t n = std::min({a.size(), b.size(), size_t(3)});
    for (size_t i = 0; i < n; ++i)
        if (a[i] != b[i])
            return false;
    return true;
}

std::string statusAsStringL(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    return {};
}

std::string trimCopyL(const std::string& s)
{
    const size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    const size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
}

std::vector<std::string> splitLinesL(const std::string& s)
{
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos <= s.size()) {
        const size_t nl = s.find('\n', pos);
        if (nl == std::string::npos) {
            out.push_back(s.substr(pos));
            break;
        }
        out.push_back(s.substr(pos, nl - pos));
        pos = nl + 1;
    }
    return out;
}

void reportAsyncCommandErrorL(Printer& printer, GcodeDispatch& gcode,
                              const std::string& /*cmdName*/,
                              const std::string& msg)
{
    printer.log(msg);
    const std::string stripped = trimCopyL(msg);
    const auto lines = splitLinesL(stripped);
    if (lines.size() > 1) {
        std::string joined;
        for (size_t i = 0; i < lines.size(); ++i) {
            if (i)
                joined += '\n';
            joined += lines[i];
        }
        gcode.respondInfo(joined, false);
    }
    gcode.respondRaw("!! " + (lines.empty() ? std::string() : lines.front()));
    printer.sendEvent("gcode:command_error");
}

void reportAsyncInternalErrorL(Printer& printer, GcodeDispatch& gcode,
                               const std::string& cmdName,
                               const std::string& msg)
{
    const std::string full =
        "Internal error on command:\"" + cmdName + "\"";
    printer.log(full);
    printer.invokeShutdown(full);
    printer.log(msg);
    reportAsyncCommandErrorL(printer, gcode, cmdName, msg);
}

Task<void> runGuardedL(Task<void> task, Printer& printer,
                       GcodeDispatch& gcode, std::string cmdName)
{
    try
    {
        co_await task;
        co_return;
    }
    catch (const CommandError& e)
    {
        reportAsyncCommandErrorL(printer, gcode, cmdName, e.what());
        co_return;
    }
    catch (const ConfigError& e)
    {
        reportAsyncCommandErrorL(printer, gcode, cmdName, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalErrorL(printer, gcode, cmdName, e.what());
        co_return;
    }
    catch (...)
    {
        reportAsyncInternalErrorL(printer, gcode, cmdName,
                                  "Unknown internal error");
        co_return;
    }
}

/// gcmd.get_command_parameters() equivalent: params map copy with
/// overrides applied as raw strings.
ParamMap paramsWithOverrides(const ParamMap& base,
                             std::initializer_list<
                                 std::pair<const char*, const char*>> ov)
{
    ParamMap out = base;
    for (const auto& [k, v] : ov)
        out.set(k, v);
    return out;
}

// ---------------------------------------------------------------------------
// Public lookups
// ---------------------------------------------------------------------------

} // namespace

ToolHead* advLookupToolHead(Printer& printer) { return lookupToolHeadL(printer); }
GcodeDispatch* advLookupGcode(Printer& printer) { return lookupGcodeL(printer); }
PrinterHoming* advLookupHoming(Printer& printer) { return lookupHomingL(printer); }

PrinterPins* advLookupPins(Printer* printer)
{
    if (!printer)
        return nullptr;
    auto obj = printer->lookupObject("pins", nullptr);
    return obj ? dynamic_cast<PrinterPins*>(obj.get()) : nullptr;
}

PrinterConfig* advLookupConfigFile(Printer& printer)
{
    auto obj = printer.lookupObject("configfile", nullptr);
    return obj ? dynamic_cast<PrinterConfig*>(obj.get()) : nullptr;
}

std::shared_ptr<GcodeCommand> advDurableGcmd(GcodeDispatch& gcode,
                                             GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

void advReportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                                const std::string& cmdName,
                                const std::string& msg)
{
    reportAsyncCommandErrorL(printer, gcode, cmdName, msg);
}

void advReportAsyncInternalError(Printer& printer, GcodeDispatch& gcode,
                                 const std::string& cmdName,
                                 const std::string& msg)
{
    reportAsyncInternalErrorL(printer, gcode, cmdName, msg);
}

Task<void> advRunGuarded(Task<void> task, Printer& printer,
                         GcodeDispatch& gcode, std::string cmdName)
{
    co_await runGuardedL(std::move(task), printer, gcode,
                         std::move(cmdName));
}

std::string advLastWord(const std::string& section)
{
    const size_t sp = section.find_last_of(' ');
    return sp == std::string::npos ? section : section.substr(sp + 1);
}

std::string advSecondWord(const std::string& section)
{
    const size_t sp1 = section.find(' ');
    if (sp1 == std::string::npos)
        return {};
    const size_t sp2 = section.find(' ', sp1 + 1);
    return section.substr(sp1 + 1,
                          sp2 == std::string::npos ? std::string::npos
                                                   : sp2 - sp1 - 1);
}

double advPyRound(double v, int digits)
{
    const double scale = std::pow(10.0, digits);
    return std::round(v * scale) / scale;
}

std::vector<std::optional<double>> advToMoveCoord(const Coord& pos)
{
    return toMoveCoordL(pos);
}

bool advCoord3Equal(const Coord& a, const Coord& b)
{
    return coord3EqualL(a, b);
}

// ---------------------------------------------------------------------------
// GenericSampleAveraging (upstream SampleAveragingHelper)
// ---------------------------------------------------------------------------

// kProbeHintTimeout is defined in Probe.hpp (same text as upstream
// HINT_TIMEOUT).

GenericSampleAveraging::GenericSampleAveraging(
    Printer& printer, ProbeParameterHelper& paramHelper,
    std::function<IProbeHwSession&(GcodeCommand&)> startSessionCb)
    : printer_(&printer), paramHelper_(&paramHelper),
      startSessionCb_(std::move(startSessionCb))
{
    printer_->registerEventHandler(
        "gcode:command_error",
        [this](const EventArgs&) {
            handleCommandError();
            return statusNull();
        });
}

void GenericSampleAveraging::handleCommandError()
{
    if (!hwSession_)
        return;
    // Upstream wraps end_probe_session() in try/except and logs.
    // endProbeSession() is a coroutine here; detach a guarded task.
    endSessionTask_ = endProbeSessionGuarded();
}

Task<void> GenericSampleAveraging::endProbeSessionGuarded()
{
    try
    {
        co_await endProbeSession();
    }
    catch (...)
    {
        printer_->log("Multi-probe end");
    }
    co_return;
}

[[noreturn]] void GenericSampleAveraging::probeStateError()
{
    throw CommandError(
        "Internal probe error - start/end probe session mismatch");
}

GenericSampleAveraging& GenericSampleAveraging::startProbeSession(
    GcodeCommand& gcmd)
{
    if (hwSession_)
        probeStateError();
    hwSession_ = &startSessionCb_(gcmd);
    results_.clear();
    return *this;
}

Task<void> GenericSampleAveraging::endProbeSession()
{
    IProbeHwSession* hw = hwSession_;
    if (!hw)
        probeStateError();
    results_.clear();
    hwSession_ = nullptr;
    co_await hw->endProbeSession();
    co_return;
}

Task<ProbeResult> GenericSampleAveraging::probe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const double curtime = printer_->reactor().monotonic();
    const StatusMap st = th->getStatus(curtime);
    std::string homedAxes;
    if (auto it = st.items.find("homed_axes"); it != st.items.end())
        homedAxes = statusAsStringL(it->second);
    if (homedAxes.find('z') == std::string::npos)
        throw CommandError("Must home before probe");

    ProbeResult epos;
    try
    {
        co_await hwSession_->runProbe(gcmd);
        const auto probed = hwSession_->pullProbedResults();
        if (probed.empty())
            throw CommandError("Probe session returned no results");
        epos = probed.front();
    }
    catch (const CommandError& e)
    {
        std::string reason = e.what();
        if (reason.find("Timeout during endstop homing") !=
            std::string::npos)
            reason += kProbeHintTimeout;
        throw CommandError(reason);
    }

    StatusMap resObj;
    resObj.items["bed_x"] = statusDouble(epos.bedX);
    resObj.items["bed_y"] = statusDouble(epos.bedY);
    resObj.items["bed_z"] = statusDouble(epos.bedZ);
    resObj.items["test_x"] = statusDouble(epos.testX);
    resObj.items["test_y"] = statusDouble(epos.testY);
    resObj.items["test_z"] = statusDouble(epos.testZ);
    StatusList resList;
    resList.items.push_back(statusObject(std::move(resObj)));
    EventArgs args;
    args.push_back(statusArray(std::move(resList)));
    printer_->sendEvent("probe:update_results", args);

    if (gcmd->command() != "G28")
        gcmd->responder()->respondInfo(
            std::format("probe: at {:.3f},{:.3f} bed will contact at "
                        "z={:.6f}",
                        epos.bedX, epos.bedY, epos.bedZ));
    co_return epos;
}

Task<void> GenericSampleAveraging::runProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    if (!hwSession_)
        probeStateError();
    const ProbeParams params = paramHelper_->getProbeParams(gcmd.get());
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const Coord thPos = th->getPosition();
    const double probex = thPos.size() > 0 ? thPos[0] : 0.;
    const double probey = thPos.size() > 1 ? thPos[1] : 0.;
    int retries = 0;
    std::vector<ProbeResult> positions;
    const size_t sampleCount =
        static_cast<size_t>(std::max(1, params.samples));
    while (positions.size() < sampleCount) {
        positions.push_back(co_await probe(gcmd));
        double zMin = positions.front().bedZ, zMax = zMin;
        for (const auto& p : positions) {
            zMin = std::min(zMin, p.bedZ);
            zMax = std::max(zMax, p.bedZ);
        }
        if (zMax - zMin > params.samplesTolerance) {
            if (retries >= params.samplesRetries)
                throw CommandError(
                    "Probe samples exceed samples_tolerance");
            gcmd->responder()->respondInfo(
                "Probe samples exceed tolerance. Retrying...");
            ++retries;
            positions.clear();
        }
        if (positions.size() < sampleCount) {
            const double curZ =
                th->getPosition().size() > 2 ? th->getPosition()[2] : 0.;
            th->manualMove(
                {probex, probey, curZ + params.sampleRetractDist},
                params.liftSpeed);
        }
    }
    const ProbeResult epos =
        calcProbeZAveragingHelper(positions, params.samplesResult);
    results_.push_back(epos);
    co_return;
}

std::vector<ProbeResult> GenericSampleAveraging::pullProbedResults()
{
    std::vector<ProbeResult> res = std::move(results_);
    results_.clear();
    return res;
}

// ---------------------------------------------------------------------------
// GenericProbeCommandHelper (upstream ProbeCommandHelper)
// ---------------------------------------------------------------------------

GenericProbeCommandHelper::GenericProbeCommandHelper(
    ConfigWrapper& config, IProbeInterface* probe,
    std::function<Task<int>(double)> queryEndstop, bool canSetZOffset)
    : printer_(config.getPrinter()), probe_(probe),
      queryEndstop_(std::move(queryEndstop)), canSetZOffset_(canSetZOffset)
{
    name_ = config.getName();
    gcode_ = lookupGcodeL(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");

    auto scheduleCmd = [this](
                           const std::string& cmd,
                           Task<void> (GenericProbeCommandHelper::*body)(
                               std::shared_ptr<GcodeCommand>),
                           const std::string& desc) {
        // See Probe.cpp: upstream probe commands serialize with the
        // gcode stream — async registration keeps later commands from
        // interleaving into the active probe session.
        gcode_->registerAsyncCommand(
            cmd,
            [this, body](GcodeCommand& gcmd) -> Task<void> {
                auto durable = advDurableGcmd(*gcode_, gcmd);
                const std::string cmdName = gcmd.command();
                // Return the Task rather than co_awaiting here: a
                // coroutine lambda trips a GCC gimplify ICE.
                return runGuardedL((this->*body)(durable), *printer_,
                                   *gcode_, cmdName);
            },
            false, desc);
    };

    scheduleCmd("QUERY_PROBE", &GenericProbeCommandHelper::cmdQueryProbe,
                "Return the status of the z-probe");
    scheduleCmd("PROBE", &GenericProbeCommandHelper::cmdProbe,
                "Probe Z-height at current XY position");
    if (canSetZOffset_) {
        scheduleCmd("PROBE_CALIBRATE",
                    &GenericProbeCommandHelper::cmdProbeCalibrate,
                    "Calibrate the probe's z_offset");
    }
    scheduleCmd("PROBE_ACCURACY",
                &GenericProbeCommandHelper::cmdProbeAccuracy,
                "Probe Z-height accuracy at current XY position");
    if (canSetZOffset_) {
        scheduleCmd("Z_OFFSET_APPLY_PROBE",
                    &GenericProbeCommandHelper::cmdZOffsetApplyProbe,
                    "Adjust the probe's z_offset");
    }
}

StatusMap GenericProbeCommandHelper::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["name"] = statusString(name_);
    out.items["last_query"] = statusInt(lastQuery_);
    StatusList l;
    for (double v : lastProbePosition_)
        l.items.push_back(statusDouble(v));
    out.items["last_probe_position"] = statusArray(std::move(l));
    out.items["last_z_result"] = statusDouble(lastZResult_);
    return out;
}

Task<void> GenericProbeCommandHelper::cmdQueryProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    if (!queryEndstop_)
        throw CommandError("Probe does not support QUERY_PROBE");
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const double printTime = th->getLastMoveTime();
    const int res = co_await queryEndstop_(printTime);
    lastQuery_ = res;
    gcmd->responder()->respondInfo(
        std::string("probe: ") + (res ? "TRIGGERED" : "open"));
    co_return;
}

Task<void> GenericProbeCommandHelper::cmdProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const ProbeResult pos = co_await advRunSingleProbe(*probe_, gcmd);
    gcmd->responder()->respondInfo(
        std::format("Result: at {:.3f},{:.3f} estimate contact at "
                    "z={:.6f}",
                    pos.bedX, pos.bedY, pos.bedZ));
    lastProbePosition_ = {pos.bedX, pos.bedY, pos.bedZ};
    const auto offsets = probe_->getOffsets(gcmd.get());
    lastZResult_ = pos.bedZ + offsets[2]; // Deprecated
    co_return;
}

void GenericProbeCommandHelper::probeCalibrateFinalize(
    const std::optional<ProbeResult>& mpresult)
{
    if (!mpresult || !probeCalibrateInfo_)
        return;
    const auto& [ppos, offsets] = *probeCalibrateInfo_;
    const double zOffset = offsets[2] - mpresult->bedZ + ppos.bedZ;
    gcode_->respondInfo(
        std::format("{}: z_offset: {:.3f}\n"
                    "The SAVE_CONFIG command will update the printer "
                    "config file\n"
                    "with the above and restart the printer.",
                    name_, zOffset));
    if (auto config = printer_->configObject())
        config->autosave().set(name_, "z_offset",
                               std::format("{:.3f}", zOffset));
}

Task<void> GenericProbeCommandHelper::cmdProbeCalibrate(
    std::shared_ptr<GcodeCommand> gcmd)
{
    verifyNoManualProbe(*printer_);
    const ProbeParams params = probe_->getProbeParams(gcmd.get());
    const ProbeResult ppos = co_await advRunSingleProbe(*probe_, gcmd);
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    Coord curpos = th->getPosition();
    if (curpos.size() > 2)
        curpos[2] += 5.;
    th->manualMove(toMoveCoordL(curpos), params.liftSpeed);
    if (curpos.size() > 0)
        curpos[0] = ppos.bedX;
    if (curpos.size() > 1)
        curpos[1] = ppos.bedY;
    th->manualMove(toMoveCoordL(curpos), params.probeSpeed);
    probeCalibrateInfo_ = {ppos, probe_->getOffsets(gcmd.get())};
    ManualProbeHelper::create(
        *printer_, gcmd,
        [this](const std::optional<ProbeResult>& r) {
            probeCalibrateFinalize(r);
        });
    co_return;
}

Task<void> GenericProbeCommandHelper::cmdProbeAccuracy(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const ProbeParams params = probe_->getProbeParams(gcmd.get());
    const int sampleCount =
        static_cast<int>(gcmd->getInt("SAMPLES", 10, 1, std::nullopt));
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const Coord startPos = th->getPosition();
    auto* responder = gcmd->responder();
    responder->respondInfo(
        std::format("PROBE_ACCURACY at X:{:.3f} Y:{:.3f} Z:{:.3f}"
                    " (samples={} retract={:.3f}"
                    " speed={:.1f} lift_speed={:.1f})\n",
                    startPos.size() > 0 ? startPos[0] : 0.,
                    startPos.size() > 1 ? startPos[1] : 0.,
                    startPos.size() > 2 ? startPos[2] : 0., sampleCount,
                    params.sampleRetractDist, params.probeSpeed,
                    params.liftSpeed));
    auto foGcmd = gcode_->createGcodeCommand(
        "", "", paramsWithOverrides(gcmd->params(), {{"SAMPLES", "1"}}));
    auto& session = probe_->startProbeSession(*foGcmd);
    for (int probeNum = 0; probeNum < sampleCount; ++probeNum) {
        co_await session.runProbe(foGcmd);
        const double liftZ =
            (th->getPosition().size() > 2 ? th->getPosition()[2] : 0.) +
            params.sampleRetractDist;
        th->manualMove({startPos.size() > 0 ? startPos[0] : 0.,
                        startPos.size() > 1 ? startPos[1] : 0., liftZ},
                       params.liftSpeed);
    }
    const auto positions = session.pullProbedResults();
    co_await session.endProbeSession();
    double maxValue = positions.front().bedZ;
    double minValue = maxValue;
    for (const auto& p : positions) {
        maxValue = std::max(maxValue, p.bedZ);
        minValue = std::min(minValue, p.bedZ);
    }
    const double rangeValue = maxValue - minValue;
    const double avgValue =
        calcProbeZAveragingHelper(positions, "average").bedZ;
    const double median =
        calcProbeZAveragingHelper(positions, "median").bedZ;
    double deviationSum = 0;
    for (const auto& p : positions)
        deviationSum += std::pow(p.bedZ - avgValue, 2.);
    const double sigma =
        std::pow(deviationSum / positions.size(), 0.5);
    responder->respondInfo(
        std::format("probe accuracy results: maximum {:.6f}, "
                    "minimum {:.6f}, range {:.6f}, "
                    "average {:.6f}, median {:.6f}, "
                    "standard deviation {:.6f}",
                    maxValue, minValue, rangeValue, avgValue, median,
                    sigma));
    co_return;
}

Task<void> GenericProbeCommandHelper::cmdZOffsetApplyProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    (void)gcmd;
    auto gmObj = printer_->lookupObject("gcode_move", nullptr);
    auto* gcodeMove =
        gmObj ? dynamic_cast<GCodeMove*>(gmObj.get()) : nullptr;
    if (!gcodeMove)
        throw ConfigError("gcode_move object not available");
    const Coord& homing = gcodeMove->homingPosition();
    const double offset = homing.size() > 2 ? homing[2] : 0.;
    if (offset == 0.) {
        gcode_->respondInfo("Nothing to do: Z Offset is 0");
        co_return;
    }
    const double zOffset = probe_->getOffsets(gcmd.get())[2];
    const double newCalibrate = zOffset - offset;
    gcode_->respondInfo(
        std::format("{}: z_offset: {:.3f}\n"
                    "The SAVE_CONFIG command will update the printer "
                    "config file\n"
                    "with the above and restart the printer.",
                    name_, newCalibrate));
    if (auto config = printer_->configObject())
        config->autosave().set(name_, "z_offset",
                               std::format("{:.3f}", newCalibrate));
    co_return;
}

Task<ProbeResult> advRunSingleProbe(IProbeInterface& probe,
                                    std::shared_ptr<GcodeCommand> gcmd)
{
    auto& session = probe.startProbeSession(*gcmd);
    co_await session.runProbe(gcmd);
    const auto results = session.pullProbedResults();
    if (results.empty())
        throw CommandError("Probe session returned no results");
    const ProbeResult pos = results.front();
    co_await session.endProbeSession();
    co_return pos;
}

// ---------------------------------------------------------------------------
// probe.py shared helpers
// ---------------------------------------------------------------------------

double advLookupMinimumZ(ConfigWrapper& config)
{
    auto zconfig = lookupZEndstopConfig(config);
    if (zconfig.has_value())
        return zconfig
            ->getFloatOr("position_min", 0., std::nullopt, std::nullopt,
                         std::nullopt, std::nullopt, false)
            .value_or(0.);
    ConfigWrapper pconfig = config.getSection("printer");
    return pconfig
        .getFloatOr("minimum_z_position", 0., std::nullopt, std::nullopt,
                    std::nullopt, std::nullopt, false)
        .value_or(0.);
}

// ---------------------------------------------------------------------------
// LookupZSteppers (upstream probe.LookupZSteppers)
// ---------------------------------------------------------------------------

LookupZSteppers::LookupZSteppers(
    ConfigWrapper& config, std::function<void(TriggerStepper*)> addStepperCb)
    : printer_(config.getPrinter()), addStepperCb_(std::move(addStepperCb))
{
    printer_->registerEventHandler(
        "klippy:mcu_identify",
        [this](const EventArgs&) {
            handleMcuIdentify();
            return statusNull();
        });
}

void LookupZSteppers::handleMcuIdentify()
{
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th || !th->getKinematics())
        return;
    for (MCUStepper* stepper : th->getKinematics()->getSteppers()) {
        if (stepper->isActiveAxis('z'))
            addStepperCb_(stepper);
    }
}

// ---------------------------------------------------------------------------
// advRegisterVirtualEndstop (upstream probe.HomingViaProbeHelper)
// ---------------------------------------------------------------------------

std::shared_ptr<ProbeVirtualEndstop> advRegisterVirtualEndstop(
    ConfigWrapper& config, double positionEndstop,
    std::function<Task<int>(double)> queryEndstopCb)
{
    auto ppins = advLookupPins(config.getPrinter());
    if (!ppins)
        throw ConfigError("pins object not available");
    auto endstop = std::make_shared<ProbeVirtualEndstop>(
        config.getPrinter(), positionEndstop, std::move(queryEndstopCb));
    ppins->registerChip("probe", endstop.get());
    return endstop;
}

// ===========================================================================
// bltouch.py — BLTouchProbe / PrinterBLTouch
// ===========================================================================

namespace {

constexpr double kBltSignalPeriod = 0.020;
constexpr double kBltMinCmdTime = 5 * kBltSignalPeriod;
constexpr double kBltTestTime = 5 * 60.;
constexpr double kBltRetryResetTime = 1.;
constexpr double kBltEndstopRestTime = .001;
constexpr double kBltEndstopSampleTime = .000015;
constexpr int kBltEndstopSampleCount = 4;

// Upstream Commands dict (name -> pulse high time within SIGNAL_PERIOD).
const std::map<std::string, double>& bltCommands()
{
    static const std::map<std::string, double> cmds = {
        {"pin_down", 0.000650},       {"touch_mode", 0.001165},
        {"pin_up", 0.001475},         {"self_test", 0.001780},
        {"reset", 0.002190},          {"set_5V_output_mode", 0.001988},
        {"set_OD_output_mode", 0.002091},
        {"output_mode_store", 0.001884},
    };
    return cmds;
}

enum class BltMulti { kOff, kFirst, kOn };
enum class BltOutputMode { kNone, k5V, kOD };

/**
 * @brief Upstream BLTouchProbe — an IEndstop delegating to the sensor
 * pin's MCU_endstop, plus the BLTouch command protocol and the hw probe
 * session used by SampleAveragingHelper.
 */
class BLTouchProbe : public IEndstop, public IProbeHwSession {
public:
    BLTouchProbe(ConfigWrapper& config, ProbeOffsetsHelper& probeOffsets,
                 ProbeParameterHelper& paramHelper);

    // -- IEndstop (delegation to mcu_endstop + BLTouch home_start) --------
    void addStepper(TriggerStepper* stepper) override {
        mcuEndstop_->addStepper(stepper);
    }
    std::vector<TriggerStepper*> getSteppers() const override {
        return mcuEndstop_->getSteppers();
    }
    Mcu* getMcu() const { return mcuEndstop_->getMcu(); }
    Completion<bool> homeStart(double printTime, double sampleTime,
                               int sampleCount, double restTime,
                               bool triggered = true) override;
    Task<double> homeWait(double homeEndTime) override {
        co_return co_await mcuEndstop_->homeWait(homeEndTime);
    }
    Task<int> queryEndstop(double printTime) override {
        co_return co_await mcuEndstop_->queryEndstop(printTime);
    }

    // -- IProbeHwSession ----------------------------------------------------
    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override;
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) override;
    std::vector<ProbeResult> pullProbedResults() override;
    Task<void> endProbeSession() override;

    /// Upstream self.query_endstop (callable for ProbeCommandHelper).
    std::function<Task<int>(double)> queryEndstopFn() const
    {
        IEndstop* es = mcuEndstop_;
        return [es](double printTime) { return es->queryEndstop(printTime); };
    }

    /// Upstream _handle_connect — coroutine form.
    Task<void> handleConnect();

private:
    void syncMcuPrintTime();
    void syncPrintTime();
    void sendCmd(const std::string& cmd, double duration = kBltMinCmdTime);
    Task<bool> verifyState(bool triggered);
    void raiseProbe();
    Task<void> verifyRaiseProbe();
    Task<void> lowerProbe();
    Task<void> testSensor();
    void setOutputMode(const std::optional<std::string>& mode);
    void storeOutputMode(const std::string& mode);
    Task<void> probePrepareAsync();
    Task<void> probeFinish();

    // Commands
    void cmdBltouchDebug(GcodeCommand& gcmd);
    void cmdBltouchStore(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    ProbeOffsetsHelper* probeOffsets_ = nullptr;
    ProbeParameterHelper* paramHelper_ = nullptr;

    bool stowOnEachSample_ = true;
    bool probeTouchMode_ = false;

    std::shared_ptr<PrinterObject> pwmOwner_;
    MCUPwm* mcuPwm_ = nullptr;
    std::shared_ptr<PrinterObject> endstopOwner_;
    McuEndstop* mcuEndstop_ = nullptr;

    double nextCmdTime_ = 0.;
    double actionEndTime_ = 0.;
    double pinMoveTime_ = 0.680;
    BltOutputMode outputMode_ = BltOutputMode::kNone;
    double nextTestTime_ = 0.;
    bool pinUpNotTriggered_ = true;
    bool pinUpTouchTriggered_ = true;

    std::optional<Completion<bool>> finishHomeComplete_;
    std::shared_ptr<Completion<void>> waitTriggerComplete_;
    Task<void> waitTriggerTask_;

    std::unique_ptr<DescendToEndstopHelper> homingHelper_;
    BltMulti multi_ = BltMulti::kOff;

    GcodeDispatch* gcode_ = nullptr;
    std::vector<Task<void>> pendingTasks_;
};

BLTouchProbe::BLTouchProbe(ConfigWrapper& config,
                           ProbeOffsetsHelper& probeOffsets,
                           ProbeParameterHelper& paramHelper)
    : printer_(config.getPrinter()), probeOffsets_(&probeOffsets),
      paramHelper_(&paramHelper)
{
    stowOnEachSample_ = config.getBoolOr("stow_on_each_sample", true)
                            .value_or(true);
    probeTouchMode_ = config.getBoolOr("probe_with_touch_mode", false)
                          .value_or(false);

    auto ppins = advLookupPins(printer_);
    if (!ppins)
        throw ConfigError("pins object not available");

    // control_pin: pwm object
    pwmOwner_ = ppins->setupPin("pwm", config.get("control_pin"));
    mcuPwm_ = dynamic_cast<MCUPwm*>(pwmOwner_.get());
    if (!mcuPwm_)
        throw ConfigError("BLTouch control_pin is not a PWM pin");
    mcuPwm_->setupMaxDuration(0.);
    mcuPwm_->setupCycleTime(kBltSignalPeriod);

    // sensor_pin: endstop object
    endstopOwner_ = ppins->setupPin("endstop", config.get("sensor_pin"));
    mcuEndstop_ = dynamic_cast<McuEndstop*>(endstopOwner_.get());
    if (!mcuEndstop_)
        throw ConfigError("BLTouch sensor_pin is not an MCU endstop");

    // set_output_mode: ['5V', 'OD', None]
    const std::optional<std::string> om =
        config.getOr("set_output_mode", std::nullopt);
    if (om.has_value()) {
        if (*om == "5V")
            outputMode_ = BltOutputMode::k5V;
        else if (*om == "OD")
            outputMode_ = BltOutputMode::kOD;
        else
            throw ConfigError(
                "Invalid value for 'set_output_mode' option in section "
                "'" + config.getName() + "'");
    }

    pinUpNotTriggered_ = config.getBoolOr("pin_up_reports_not_triggered",
                                          true)
                             .value_or(true);
    pinUpTouchTriggered_ =
        config.getBoolOr("pin_up_touch_mode_reports_triggered", true)
            .value_or(true);
    pinMoveTime_ = config.getFloatOr("pin_move_time", 0.680, 0.,
                                     std::nullopt, 0., std::nullopt)
                       .value_or(0.680);

    // Probing via homing to endstop
    homingHelper_ = std::make_unique<DescendToEndstopHelper>(
        config, this, endstopOwner_, *probeOffsets_, *paramHelper_, true);

    gcode_ = lookupGcodeL(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");
    gcode_->registerCommand(
        "BLTOUCH_DEBUG", [this](GcodeCommand& gcmd) {
            cmdBltouchDebug(gcmd);
        },
        false, "Send a command to the bltouch for debugging");
    gcode_->registerCommand(
        "BLTOUCH_STORE", [this](GcodeCommand& gcmd) {
            cmdBltouchStore(gcmd);
        },
        false, "Store an output mode in the BLTouch EEPROM");

    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) {
            auto t = handleConnect();
            pendingTasks_.push_back(std::move(t));
            return statusNull();
        });
}

void BLTouchProbe::syncMcuPrintTime()
{
    const double curtime = printer_->reactor().monotonic();
    const double estTime = mcuPwm_->getMcu()->estimatedPrintTime(curtime);
    nextCmdTime_ = std::max(nextCmdTime_, estTime + kBltMinCmdTime);
}

void BLTouchProbe::syncPrintTime()
{
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const double printTime = th->getLastMoveTime();
    if (nextCmdTime_ > printTime)
        th->dwell(nextCmdTime_ - printTime);
    else
        nextCmdTime_ = printTime;
}

void BLTouchProbe::sendCmd(const std::string& cmd, double duration)
{
    auto it = bltCommands().find(cmd);
    if (it == bltCommands().end())
        throw CommandError("Unknown BLTouch command '" + cmd + "'");
    Mcu& mcu = *mcuPwm_->getMcu();
    int64_t cmdClock = mcu.printTimeToClock(nextCmdTime_);
    const double pulse =
        static_cast<int64_t>((duration - kBltMinCmdTime) /
                             kBltSignalPeriod) *
        kBltSignalPeriod;
    cmdClock += mcu.secondsToClock(std::max(kBltMinCmdTime, pulse));
    const double endTime = mcu.clockToPrintTime(cmdClock);
    mcuPwm_->setPwm(nextCmdTime_, it->second / kBltSignalPeriod);
    mcuPwm_->setPwm(endTime, 0.);
    actionEndTime_ = nextCmdTime_ + duration;
    nextCmdTime_ =
        std::max(actionEndTime_, endTime + kBltMinCmdTime);
}

Task<bool> BLTouchProbe::verifyState(bool triggered)
{
    // Perform endstop check to verify bltouch reports desired state.
    mcuEndstop_->homeStart(actionEndTime_, kBltEndstopSampleTime,
                           kBltEndstopSampleCount, kBltEndstopRestTime,
                           triggered);
    try
    {
        const double triggerTime =
            co_await mcuEndstop_->homeWait(actionEndTime_ + 0.100);
        co_return triggerTime > 0.;
    }
    catch (const CommandError&)
    {
        co_return false;
    }
}

void BLTouchProbe::raiseProbe()
{
    syncMcuPrintTime();
    if (!pinUpNotTriggered_)
        sendCmd("reset");
    sendCmd("pin_up", pinMoveTime_);
}

Task<void> BLTouchProbe::verifyRaiseProbe()
{
    if (!pinUpNotTriggered_) {
        co_return; // No way to verify raise attempt
    }
    for (int retry = 0; retry < 3; ++retry) {
        const bool success = co_await verifyState(false);
        if (success)
            co_return;
        if (retry >= 2)
            throw CommandError("BLTouch failed to raise probe");
        GcodeDispatch* gcode = gcode_;
        if (gcode)
            gcode->respondInfo(
                "Failed to verify BLTouch probe is raised; retrying.");
        syncMcuPrintTime();
        sendCmd("reset", kBltRetryResetTime);
        sendCmd("pin_up", pinMoveTime_);
    }
    co_return;
}

Task<void> BLTouchProbe::lowerProbe()
{
    co_await testSensor();
    syncPrintTime();
    sendCmd("pin_down", pinMoveTime_);
    if (probeTouchMode_)
        sendCmd("touch_mode");
    co_return;
}

Task<void> BLTouchProbe::testSensor()
{
    if (!pinUpTouchTriggered_) {
        co_return; // Nothing to test
    }
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const double printTime = th->getLastMoveTime();
    if (printTime < nextTestTime_) {
        nextTestTime_ = printTime + kBltTestTime;
        co_return;
    }
    // Raise the bltouch probe and test if probe is raised
    syncPrintTime();
    for (int retry = 0; retry < 3; ++retry) {
        sendCmd("pin_up", pinMoveTime_);
        sendCmd("touch_mode");
        const bool success = co_await verifyState(true);
        syncPrintTime();
        if (success) {
            nextTestTime_ = printTime + kBltTestTime;
            co_return;
        }
        if (retry >= 2)
            throw CommandError("BLTouch failed to verify sensor state");
        if (gcode_)
            gcode_->respondInfo(
                "BLTouch failed to verify sensor state; retrying.");
        sendCmd("reset", kBltRetryResetTime);
    }
    co_return;
}

IProbeHwSession& BLTouchProbe::startProbeSession(GcodeCommand& /*gcmd*/)
{
    homingHelper_->clearTriggerPositions();
    if (!stowOnEachSample_)
        multi_ = BltMulti::kFirst;
    return *this;
}

Task<void> BLTouchProbe::probePrepareAsync()
{
    if (multi_ == BltMulti::kOff || multi_ == BltMulti::kFirst) {
        co_await lowerProbe();
        if (multi_ == BltMulti::kFirst)
            multi_ = BltMulti::kOn;
    }
    syncPrintTime();
    co_return;
}

Completion<bool> BLTouchProbe::homeStart(double printTime,
                                         double sampleTime,
                                         int sampleCount,
                                         double restTime, bool triggered)
{
    restTime = std::min(restTime, kBltEndstopRestTime);
    finishHomeComplete_ = mcuEndstop_->homeStart(
        printTime, sampleTime, sampleCount, restTime, triggered);
    waitTriggerComplete_ =
        std::make_shared<Completion<void>>(printer_->reactor());
    // Schedule the wait_for_trigger callback as a coroutine: upstream
    // registers a reactor callback that blocks on the completion.
    // (shared_ptr so the captured Completion stays non-const for
    // co_await.)
    auto comp = std::make_shared<Completion<bool>>(*finishHomeComplete_);
    auto wtc = waitTriggerComplete_;
    auto self = this;
    waitTriggerTask_ = [self, comp, wtc]() -> Task<void> {
        co_await *comp;
        if (self->multi_ == BltMulti::kOff)
            self->raiseProbe();
        wtc->complete();
        co_return;
    }();
    return *finishHomeComplete_;
}

Task<void> BLTouchProbe::probeFinish()
{
    if (waitTriggerComplete_)
        co_await *waitTriggerComplete_;
    if (multi_ == BltMulti::kOff)
        co_await verifyRaiseProbe();
    syncPrintTime();
    co_return;
}

Task<void> BLTouchProbe::runProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    co_await probePrepareAsync();
    std::exception_ptr ep;
    try
    {
        co_await homingHelper_->descendUntilTrigger(gcmd);
    }
    catch (const CommandError&)
    {
        // Upstream only finishes the probe on command_error.
        ep = std::current_exception();
    }
    // Upstream runs _probe_finish() inside the except handler then
    // re-raises; co_await is not permitted inside catch, so defer.
    co_await probeFinish();
    if (ep)
        std::rethrow_exception(ep);
    co_return;
}

std::vector<ProbeResult> BLTouchProbe::pullProbedResults()
{
    return homingHelper_->pullTriggerPositions();
}

Task<void> BLTouchProbe::endProbeSession()
{
    homingHelper_->clearTriggerPositions();
    if (!stowOnEachSample_) {
        syncPrintTime();
        raiseProbe();
        co_await verifyRaiseProbe();
        syncPrintTime();
        multi_ = BltMulti::kOff;
    }
    co_return;
}

Task<void> BLTouchProbe::handleConnect()
{
    try
    {
        syncMcuPrintTime();
        nextCmdTime_ += 0.200;
        setOutputMode(outputMode_ == BltOutputMode::k5V   ? std::optional<std::string>("5V")
                      : outputMode_ == BltOutputMode::kOD ? std::optional<std::string>("OD")
                                                           : std::nullopt);
        raiseProbe();
        co_await verifyRaiseProbe();
    }
    catch (const CommandError& e)
    {
        printer_->log(std::string("BLTouch raise probe error: ") + e.what());
    }
    co_return;
}

void BLTouchProbe::setOutputMode(const std::optional<std::string>& mode)
{
    // BLTOUCH pre V3.0: no reaction. V3.0/V3.1: sets the mode.
    if (!mode.has_value())
        return;
    printer_->log("BLTouch set output mode: " + *mode);
    syncMcuPrintTime();
    if (*mode == "5V")
        sendCmd("set_5V_output_mode");
    if (*mode == "OD")
        sendCmd("set_OD_output_mode");
}

void BLTouchProbe::storeOutputMode(const std::string& mode)
{
    printer_->log("BLTouch store output mode: " + mode);
    syncPrintTime();
    sendCmd("pin_down");
    sendCmd(mode == "5V" ? "set_5V_output_mode" : "set_OD_output_mode");
    sendCmd("output_mode_store");
    sendCmd(mode == "5V" ? "set_5V_output_mode" : "set_OD_output_mode");
    sendCmd("pin_up");
}

void BLTouchProbe::cmdBltouchDebug(GcodeCommand& gcmd)
{
    const std::string cmd = gcmd.get("COMMAND", "");
    if (cmd.empty() || !bltCommands().count(cmd)) {
        std::string names;
        bool first = true;
        for (const auto& [name, _] : bltCommands()) {
            if (!first)
                names += ", ";
            names += name;
            first = false;
        }
        gcmd.responder()->respondInfo("BLTouch commands: " + names);
        return;
    }
    gcmd.responder()->respondInfo(
        "Sending BLTOUCH_DEBUG COMMAND=" + cmd);
    syncPrintTime();
    sendCmd(cmd, pinMoveTime_);
    syncPrintTime();
}

void BLTouchProbe::cmdBltouchStore(GcodeCommand& gcmd)
{
    const std::string cmd = gcmd.get("MODE", "");
    if (cmd != "5V" && cmd != "OD") {
        gcmd.responder()->respondInfo("BLTouch output modes: 5V, OD");
        return;
    }
    gcmd.responder()->respondInfo(
        "Storing BLTouch output mode: " + cmd);
    syncPrintTime();
    storeOutputMode(cmd);
    syncPrintTime();
}

} // namespace

// ---------------------------------------------------------------------------
// PrinterBLTouch (upstream PrinterBLTouch)
// ---------------------------------------------------------------------------

class PrinterBLTouch : public PrinterObject, public IProbeInterface {
public:
    explicit PrinterBLTouch(ConfigWrapper& config)
        : PrinterObject(config.getPrinter()), printer_(config.getPrinter()),
          probeOffsets_(config), paramHelper_(config)
    {
        mcuProbe_ = std::make_unique<BLTouchProbe>(config, probeOffsets_,
                                                   paramHelper_);
        probeSession_ = std::make_unique<GenericSampleAveraging>(
            *printer_, paramHelper_,
            [this](GcodeCommand& gcmd) -> IProbeHwSession& {
                mcuProbe_->startProbeSession(gcmd);
                return *mcuProbe_;
            });
        cmdHelper_ = std::make_unique<GenericProbeCommandHelper>(
            config, this, mcuProbe_->queryEndstopFn());
        virtualEndstop_ = advRegisterVirtualEndstop(
            config, probeOffsets_.getOffsets()[2],
            mcuProbe_->queryEndstopFn());
    }

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override
    {
        return cmdHelper_->getStatus(eventtime);
    }

    ProbeParams getProbeParams(const GcodeCommand* gcmd) const override
    {
        return paramHelper_.getProbeParams(gcmd);
    }
    std::array<double, 3> getOffsets(const GcodeCommand*) const override
    {
        return probeOffsets_.getOffsets();
    }
    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        return probeSession_->startProbeSession(gcmd);
    }

private:
    Printer* printer_ = nullptr;
    ProbeOffsetsHelper probeOffsets_;
    ProbeParameterHelper paramHelper_;
    std::unique_ptr<BLTouchProbe> mcuProbe_;
    std::unique_ptr<GenericSampleAveraging> probeSession_;
    std::unique_ptr<GenericProbeCommandHelper> cmdHelper_;
    std::shared_ptr<ProbeVirtualEndstop> virtualEndstop_;
};

// ===========================================================================
// smart_effector.py — ControlPinHelper / SmartEffectorProbe /
//                    PrinterSmartEffector
// ===========================================================================

namespace {

constexpr double kSeBitsPerSecond = 1000.;

/**
 * @brief Upstream ControlPinHelper — bit-banged serial output on a raw
 * MCU pin (not a full pin object): registers config_digital_out and
 * queue_digital_out commands directly.
 */
class ControlPinHelper {
public:
    ControlPinHelper(Mcu& mcu, const PinParams& pinParams);

    /// Upstream write_bits(start_time, bit_stream) -> end print time.
    double writeBits(double startTime,
                     const std::vector<int>& bitStream);

private:
    void buildConfig();

    Mcu* mcu_ = nullptr;
    std::string pin_;
    int startValue_ = 0;
    int invert_ = 0;
    int oid_ = 0;
    std::optional<McuCommand> setCmd_;
};

ControlPinHelper::ControlPinHelper(Mcu& mcu, const PinParams& pinParams)
    : mcu_(&mcu), pin_(pinParams.pin),
      startValue_(pinParams.invert ? 1 : 0), invert_(pinParams.invert ? 1 : 0)
{
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void ControlPinHelper::buildConfig()
{
    mcu_->requestMoveQueueSlot();
    oid_ = mcu_->createOid();
    mcu_->addConfigCmd(std::format(
        "config_digital_out oid={} pin={} value={} default_value={} "
        "max_duration={}",
        oid_, pin_, startValue_, startValue_, 0));
    const uint32_t cmdQueue = mcu_->allocCommandQueue();
    setCmd_ = mcu_->lookupCommand(
        "queue_digital_out oid=%c clock=%u on_ticks=%u", cmdQueue);
}

double ControlPinHelper::writeBits(double startTime,
                                   const std::vector<int>& bitStream)
{
    if (!setCmd_.has_value())
        throw CommandError(
            "SmartEffector control pin not configured (MCU not ready)");
    const double bitStep = 1. / kSeBitsPerSecond;
    int lastValue = startValue_;
    double bitTime = startTime;
    int value = startValue_;
    for (int b : bitStream) {
        value = (b != 0 ? 1 : 0) ^ invert_;
        if (value != lastValue) {
            const int64_t clock = mcu_->printTimeToClock(bitTime);
            // queue_digital_out oid=%c clock=%u on_ticks=%u
            protocol::ParamValue p0;
            p0.integer = static_cast<int32_t>(oid_ & 0xff);
            p0.isInteger = true;
            protocol::ParamValue p1;
            p1.integer = static_cast<int32_t>(clock & 0xffffffffu);
            p1.isInteger = true;
            protocol::ParamValue p2;
            p2.integer = value;
            p2.isInteger = true;
            setCmd_->send({p0, p1, p2});
            lastValue = value;
        }
        bitTime += bitStep;
    }
    // After the last bit, the signal must return to its start value.
    if (value != startValue_) {
        const int64_t clock = mcu_->printTimeToClock(bitTime);
        protocol::ParamValue p0;
        p0.integer = static_cast<int32_t>(oid_ & 0xff);
        p0.isInteger = true;
        protocol::ParamValue p1;
        p1.integer = static_cast<int32_t>(clock & 0xffffffffu);
        p1.isInteger = true;
        protocol::ParamValue p2;
        p2.integer = startValue_;
        p2.isInteger = true;
        setCmd_->send({p0, p1, p2});
        bitTime += bitStep;
    }
    return bitTime;
}

/**
 * @brief Upstream SmartEffectorProbe — wraps ProbeEndstopWrapper for
 * probing plus the SET_SMART_EFFECTOR bit-stream programming interface.
 */
class SmartEffectorProbe : public IProbeHwSession {
public:
    SmartEffectorProbe(ConfigWrapper& config,
                       ProbeOffsetsHelper& probeOffsets,
                       ProbeParameterHelper& paramHelper);

    // -- probe session interface -------------------------------------------
    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        probeWrapper_.startProbeSession(gcmd);
        return *this;
    }
    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) override
    {
        probePrepare();
        try
        {
            co_await probeWrapper_.runProbe(gcmd);
        }
        catch (const CommandError&)
        {
            probeFinish();
            throw;
        }
        probeFinish();
        co_return;
    }
    std::vector<ProbeResult> pullProbedResults() override
    {
        return probeWrapper_.pullProbedResults();
    }
    Task<void> endProbeSession() override
    {
        // Upstream end_probe_session is synchronous.
        probeWrapper_.endProbeSession();
        co_return;
    }

    /// Upstream self.query_endstop.
    std::function<Task<int>(double)> queryEndstopFn() const
    {
        return probeWrapper_.queryEndstop();
    }

private:
    void probePrepare();
    void probeFinish();
    Task<void> sendCommand(std::vector<uint8_t> buf);
    void cmdSetSmartEffector(GcodeCommand& gcmd);
    void cmdResetSmartEffector(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    double probeAccel_ = 0.;
    double recoveryTime_ = 0.4;
    double oldMaxAccel_ = 0.;
    ProbeEndstopWrapper probeWrapper_;
    std::unique_ptr<ControlPinHelper> controlPin_;
    GcodeDispatch* gcode_ = nullptr;
    std::vector<Task<void>> pendingTasks_;
};

SmartEffectorProbe::SmartEffectorProbe(
    ConfigWrapper& config, ProbeOffsetsHelper& probeOffsets,
    ProbeParameterHelper& paramHelper)
    : printer_(config.getPrinter()),
      probeAccel_(config.getFloatOr("probe_accel", 0., 0., std::nullopt,
                                    std::nullopt, std::nullopt)
                      .value_or(0.)),
      recoveryTime_(config.getFloatOr("recovery_time", 0.4, 0.,
                                      std::nullopt, std::nullopt,
                                      std::nullopt)
                        .value_or(0.4)),
      probeWrapper_(config, probeOffsets, paramHelper)
{
    gcode_ = lookupGcodeL(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");

    const std::optional<std::string> controlPin =
        config.getOr("control_pin", std::nullopt);
    if (controlPin.has_value()) {
        auto ppins = advLookupPins(printer_);
        if (!ppins)
            throw ConfigError("pins object not available");
        PinParams pinParams = ppins->lookupPin(*controlPin, true, false);
        auto* chip = dynamic_cast<Mcu*>(pinParams.chip);
        if (!chip)
            throw ConfigError(
                "SmartEffector control_pin is not on an MCU");
        controlPin_ = std::make_unique<ControlPinHelper>(*chip, pinParams);
        gcode_->registerCommand(
            "RESET_SMART_EFFECTOR",
            [this](GcodeCommand& gcmd) { cmdResetSmartEffector(gcmd); },
            false, "Reset SmartEffector settings (sensitivity)");
    }
    gcode_->registerCommand(
        "SET_SMART_EFFECTOR",
        [this](GcodeCommand& gcmd) { cmdSetSmartEffector(gcmd); },
        false, "Set SmartEffector parameters");
}

void SmartEffectorProbe::probePrepare()
{
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    if (probeAccel_ != 0.) {
        const double systime = printer_->reactor().monotonic();
        const StatusMap st = th->getStatus(systime);
        if (auto it = st.items.find("max_accel"); it != st.items.end()) {
            if (const auto* d = std::get_if<double>(&it->second.data))
                oldMaxAccel_ = *d;
            else if (const auto* i =
                         std::get_if<int64_t>(&it->second.data))
                oldMaxAccel_ = static_cast<double>(*i);
        }
        if (gcode_)
            gcode_->runScriptFromCommand(
                std::format("M204 S{:.3f}", probeAccel_));
    }
    if (recoveryTime_ != 0.)
        th->dwell(recoveryTime_);
}

void SmartEffectorProbe::probeFinish()
{
    if (probeAccel_ != 0. && gcode_)
        gcode_->runScriptFromCommand(
            std::format("M204 S{:.3f}", oldMaxAccel_));
}

Task<void> SmartEffectorProbe::sendCommand(std::vector<uint8_t> buf)
{
    // Each byte is sent as
    // [0 0 1 0 b7 b6 b5 b4 !b4 b3 b2 b1 b0 !b0]
    std::vector<int> bitStream;
    for (uint8_t b0 : buf) {
        const int b = b0 & 0xFF;
        bitStream.insert(bitStream.end(), {0, 0, 1, 0});
        bitStream.insert(bitStream.end(),
                         {b & 0x80, b & 0x40, b & 0x20, b & 0x10});
        bitStream.push_back((~b) & 0x10);
        bitStream.insert(bitStream.end(),
                         {b & 0x08, b & 0x04, b & 0x02, b & 0x01});
        bitStream.push_back((~b) & 0x01);
    }
    // Wait for previous actions to finish
    ToolHead* th = lookupToolHeadL(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    co_await th->waitMovesTask();
    const double startTime = th->getLastMoveTime();
    const double endTime =
        controlPin_->writeBits(startTime, bitStream);
    th->dwell(endTime - startTime);
    co_await th->waitMovesTask();
    co_return;
}

void SmartEffectorProbe::cmdSetSmartEffector(GcodeCommand& gcmd)
{
    // SENSITIVITY has no default upstream; presence is detected via
    // get_int(..., None) — emulate with a param lookup.
    std::optional<int64_t> sensitivity;
    if (const std::string* s = gcmd.params().find("SENSITIVITY"))
        sensitivity = std::stoll(*s);
    std::vector<std::string> respondInfo;
    if (sensitivity.has_value()) {
        if (*sensitivity < 0 || *sensitivity > 255)
            throw CommandError(
                "SENSITIVITY must be between 0 and 255");
        if (!controlPin_)
            throw CommandError(
                "control_pin must be set in [smart_effector] for "
                "sensitivity programming");
        const uint8_t sens = static_cast<uint8_t>(*sensitivity);
        auto task = sendCommand({105, sens,
                                 static_cast<uint8_t>(255 - sens)});
        pendingTasks_.push_back(std::move(task));
        respondInfo.push_back(
            std::format("sensitivity: {}", *sensitivity));
    }
    const double newAccel = gcmd.getFloat("ACCEL", probeAccel_, 0.,
                                          std::nullopt, std::nullopt,
                                          std::nullopt);
    const double newRecovery = gcmd.getFloat(
        "RECOVERY_TIME", recoveryTime_, 0., std::nullopt, std::nullopt,
        std::nullopt);
    probeAccel_ = newAccel;
    recoveryTime_ = newRecovery;
    if (probeAccel_ != 0.)
        respondInfo.push_back(
            std::format("probing accelartion: {:.3f}", probeAccel_));
    else
        respondInfo.push_back("probing acceleration control disabled");
    if (recoveryTime_ != 0.)
        respondInfo.push_back(
            std::format("probe recovery time: {:.3f}", recoveryTime_));
    else
        respondInfo.push_back("probe recovery time disabled");
    std::string joined;
    for (size_t i = 0; i < respondInfo.size(); ++i) {
        if (i)
            joined += '\n';
        joined += respondInfo[i];
    }
    gcmd.responder()->respondInfo("SmartEffector:\n" + joined);
}

void SmartEffectorProbe::cmdResetSmartEffector(GcodeCommand& gcmd)
{
    if (!controlPin_)
        throw CommandError(
            "control_pin must be set in [smart_effector]");
    auto task = sendCommand({131, 131});
    pendingTasks_.push_back(std::move(task));
    gcmd.responder()->respondInfo(
        "SmartEffector sensitivity was reset");
}

} // namespace

// ---------------------------------------------------------------------------
// PrinterSmartEffector (upstream PrinterSmartEffector)
// ---------------------------------------------------------------------------

class PrinterSmartEffector : public PrinterObject, public IProbeInterface {
public:
    explicit PrinterSmartEffector(ConfigWrapper& config)
        : PrinterObject(config.getPrinter()), printer_(config.getPrinter()),
          probeOffsets_(config), paramHelper_(config)
    {
        mcuProbe_ = std::make_unique<SmartEffectorProbe>(
            config, probeOffsets_, paramHelper_);
        probeSession_ = std::make_unique<GenericSampleAveraging>(
            *printer_, paramHelper_,
            [this](GcodeCommand& gcmd) -> IProbeHwSession& {
                mcuProbe_->startProbeSession(gcmd);
                return *mcuProbe_;
            });
        cmdHelper_ = std::make_unique<GenericProbeCommandHelper>(
            config, this, mcuProbe_->queryEndstopFn());
        virtualEndstop_ = advRegisterVirtualEndstop(
            config, probeOffsets_.getOffsets()[2],
            mcuProbe_->queryEndstopFn());
    }

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override
    {
        return cmdHelper_->getStatus(eventtime);
    }

    ProbeParams getProbeParams(const GcodeCommand* gcmd) const override
    {
        return paramHelper_.getProbeParams(gcmd);
    }
    std::array<double, 3> getOffsets(const GcodeCommand*) const override
    {
        return probeOffsets_.getOffsets();
    }
    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        return probeSession_->startProbeSession(gcmd);
    }

private:
    Printer* printer_ = nullptr;
    ProbeOffsetsHelper probeOffsets_;
    ProbeParameterHelper paramHelper_;
    std::unique_ptr<SmartEffectorProbe> mcuProbe_;
    std::unique_ptr<GenericSampleAveraging> probeSession_;
    std::unique_ptr<GenericProbeCommandHelper> cmdHelper_;
    std::shared_ptr<ProbeVirtualEndstop> virtualEndstop_;
};

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerAdvancedProbeModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "bltouch", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterBLTouch>(config);
        });
    registry.registerModule(
        "smart_effector", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterSmartEffector>(config);
        });
    registerLoadCellModules(registry);
    registerEddyCurrentModules(registry);
    registerAngleModules(registry);
}

} // namespace tether::klipper::host
