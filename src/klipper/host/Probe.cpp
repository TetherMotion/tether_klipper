// SPDX-License-Identifier: Apache-2.0 OR MIT
// Probe.cpp — master port of klippy/extras/probe.py (KLIPPY-036)

#include "tether/klipper/host/Probe.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

ToolHead* lookupToolHead(Printer& printer)
{
    auto obj = printer.lookupObject("toolhead", nullptr);
    return obj ? dynamic_cast<ToolHead*>(obj.get()) : nullptr;
}

GcodeDispatch* lookupGcode(Printer& printer)
{
    auto obj = printer.lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

PrinterHoming* lookupHoming(Printer& printer)
{
    auto obj = printer.lookupObject("homing", nullptr);
    return obj ? dynamic_cast<PrinterHoming*>(obj.get()) : nullptr;
}

/// Convert a (possibly short) Coord / value list into the
/// vector<optional<double>> manual_move form (missing -> keep current).
std::vector<std::optional<double>> toMoveCoord(const Coord& pos)
{
    std::vector<std::optional<double>> out;
    out.reserve(pos.size());
    for (double v : pos)
        out.push_back(v);
    return out;
}

/// Durable copy of a live gcode command for use inside reactor Tasks
/// (the stack GcodeCommand dies when the handler returns).
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

/// Extract a string from a StatusValue ("" when not a string).
std::string statusAsString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    return {};
}

std::string trimCopy(const std::string& s)
{
    const size_t b = s.find_first_not_of(" \t\n\r\f\v");
    if (b == std::string::npos)
        return {};
    const size_t e = s.find_last_not_of(" \t\n\r\f\v");
    return s.substr(b, e - b + 1);
}

/// Compare only the first three coord entries (upstream [:3] slices).
bool coord3Equal(const Coord& a, const Coord& b)
{
    const size_t n = std::min({a.size(), b.size(), size_t(3)});
    for (size_t i = 0; i < n; ++i)
        if (a[i] != b[i])
            return false;
    return true;
}

std::vector<std::string> splitLines(const std::string& s)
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

/*
 * Report an async command failure the way GcodeDispatch::processCommands
 * does for a synchronous CommandError (respond_error + command_error
 * event).  The is_file_input exit path is not replicated (private state).
 */
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& cmdName,
                             const std::string& msg)
{
    printer.log(msg);
    const std::string stripped = trimCopy(msg);
    const auto lines = splitLines(stripped);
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
    (void)cmdName;
}

void reportAsyncInternalError(Printer& printer, GcodeDispatch& gcode,
                              const std::string& cmdName,
                              const std::string& msg)
{
    const std::string full =
        "Internal error on command:\"" + cmdName + "\"";
    printer.log(full);
    printer.invokeShutdown(full);
    printer.log(msg);
    reportAsyncCommandError(printer, gcode, cmdName, msg);
}

/**
 * @brief Await @p task inside a fire-and-forget reactor Task, mapping
 * exceptions onto the synchronous-dispatcher error paths.
 */
Task<void> runGuarded(Task<void> task, Printer& printer,
                      GcodeDispatch& gcode, std::string cmdName)
{
    try
    {
        co_await task;
        co_return;
    }
    catch (const CommandError& e)
    {
        reportAsyncCommandError(printer, gcode, cmdName, e.what());
        co_return;
    }
    catch (const std::exception& e)
    {
        reportAsyncInternalError(printer, gcode, cmdName, e.what());
        co_return;
    }
}

} // namespace

// ---------------------------------------------------------------------------
// calc_probe_z_average (upstream module function)
// ---------------------------------------------------------------------------

ProbeResult calcProbeZAveragingHelper(
    const std::vector<ProbeResult>& positions, const std::string& method)
{
    if (positions.empty())
        throw CommandError("calc_probe_z_average: no positions");
    if (method != "median") {
        // Use mean average over all six fields.
        const double invCount = 1. / static_cast<double>(positions.size());
        ProbeResult r{};
        for (const auto& p : positions) {
            r.bedX += p.bedX;
            r.bedY += p.bedY;
            r.bedZ += p.bedZ;
            r.testX += p.testX;
            r.testY += p.testY;
            r.testZ += p.testZ;
        }
        r.bedX *= invCount;
        r.bedY *= invCount;
        r.bedZ *= invCount;
        r.testX *= invCount;
        r.testY *= invCount;
        r.testZ *= invCount;
        return r;
    }
    // Use median (stable sort by bed_z, matching Python sorted()).
    std::vector<ProbeResult> zSorted = positions;
    std::stable_sort(zSorted.begin(), zSorted.end(),
                     [](const ProbeResult& a, const ProbeResult& b) {
                         return a.bedZ < b.bedZ;
                     });
    const size_t middle = zSorted.size() / 2;
    if ((zSorted.size() & 1) == 1)
        return zSorted[middle];
    // even number of samples -> average of the two middle entries
    return calcProbeZAveragingHelper(
        {zSorted[middle - 1], zSorted[middle]}, "average");
}

// ---------------------------------------------------------------------------
// ProbeParameterHelper
// ---------------------------------------------------------------------------

ProbeParameterHelper::ProbeParameterHelper(ConfigWrapper& config)
{
    printer_ = config.getPrinter();
    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("gcode object not available");
    dummyGcmd_ = gcode_->createGcodeCommand("", "", ParamMap{});

    // Configurable probing speeds
    speed_ = config.getFloatOr("speed", 5.0, std::nullopt, std::nullopt,
                               0., std::nullopt).value_or(5.0);
    liftSpeed_ = config.getFloatOr(
        "lift_speed", speed_, std::nullopt, std::nullopt, 0.,
        std::nullopt).value_or(speed_);
    // Multi-sample support (for improved accuracy)
    sampleCount_ = static_cast<int>(
        config.getIntOr("samples", 1, 1, std::nullopt).value_or(1));
    sampleRetractDist_ = config.getFloatOr(
        "sample_retract_dist", 2., std::nullopt, std::nullopt, 0.,
        std::nullopt).value_or(2.);
    samplesResult_ =
        config.getChoiceOr<std::string, std::string>(
            "samples_result",
            {{"median", "median"}, {"average", "average"}}, "average")
            .value_or("average");
    samplesTolerance_ = config.getFloatOr(
        "samples_tolerance", 0.100, 0., std::nullopt, std::nullopt,
        std::nullopt).value_or(0.100);
    samplesRetries_ = static_cast<int>(
        config.getIntOr("samples_tolerance_retries", 0, 0, std::nullopt)
            .value_or(0));
}

ProbeParams ProbeParameterHelper::getProbeParams(
    const GcodeCommand* gcmd) const
{
    const GcodeCommand& gc = gcmd ? *gcmd : *dummyGcmd_;
    ProbeParams p;
    p.probeSpeed = gc.getFloat("PROBE_SPEED", speed_, std::nullopt,
                               std::nullopt, 0., std::nullopt);
    p.liftSpeed = gc.getFloat("LIFT_SPEED", liftSpeed_, std::nullopt,
                              std::nullopt, 0., std::nullopt);
    p.samples = static_cast<int>(
        gc.getInt("SAMPLES", sampleCount_, 1, std::nullopt));
    p.sampleRetractDist = gc.getFloat(
        "SAMPLE_RETRACT_DIST", sampleRetractDist_, std::nullopt,
        std::nullopt, 0., std::nullopt);
    p.samplesTolerance = gc.getFloat(
        "SAMPLES_TOLERANCE", samplesTolerance_, 0., std::nullopt,
        std::nullopt, std::nullopt);
    p.samplesRetries = static_cast<int>(gc.getInt(
        "SAMPLES_TOLERANCE_RETRIES", samplesRetries_, 0, std::nullopt));
    p.samplesResult = gc.get("SAMPLES_RESULT", samplesResult_);
    return p;
}

// ---------------------------------------------------------------------------
// ProbeOffsetsHelper
// ---------------------------------------------------------------------------

ProbeOffsetsHelper::ProbeOffsetsHelper(ConfigWrapper& config)
{
    offsets_[0] = config.getFloatOr("x_offset", 0.).value_or(0.);
    offsets_[1] = config.getFloatOr("y_offset", 0.).value_or(0.);
    offsets_[2] = config.getFloat("z_offset");
}

// ---------------------------------------------------------------------------
// DescendToEndstopHelper (+ LookupZSteppers)
// ---------------------------------------------------------------------------

DescendToEndstopHelper::DescendToEndstopHelper(
    ConfigWrapper& config, IEndstop* probeEndstop,
    std::shared_ptr<PrinterObject> probeEndstopOwner,
    ProbeOffsetsHelper& probeOffsets, ProbeParameterHelper& paramHelper,
    bool alwaysCheckMovement)
    : printer_(config.getPrinter()), probe_(probeEndstop),
      probeOwner_(std::move(probeEndstopOwner)),
      probeOffsets_(&probeOffsets), paramHelper_(&paramHelper),
      alwaysCheckMovement_(alwaysCheckMovement)
{
    // Upstream lookup_minimum_z(config)
    if (auto zconfig = lookupZEndstopConfig(config))
        zMinPosition_ = zconfig->getFloatOr(
            "position_min", 0., std::nullopt, std::nullopt, std::nullopt,
            std::nullopt, false).value_or(0.);
    else
        zMinPosition_ = config.getSection("printer").getFloatOr(
            "minimum_z_position", 0., std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, false).value_or(0.);

    // Upstream LookupZSteppers: add z steppers to the probe endstop when
    // the MCU identifies.  The 'klippy:mcu_identify' event is registered
    // for parity; addZSteppers() is also called lazily (idempotent) since
    // the event may not have fired by probe time.
    printer_->registerEventHandler(
        "klippy:mcu_identify",
        [this](const EventArgs&) {
            addZSteppers();
            return statusNull();
        });
    addZSteppers();
}

void DescendToEndstopHelper::addZSteppers()
{
    ToolHead* th = lookupToolHead(*printer_);
    if (!th || !th->getKinematics())
        return;
    for (MCUStepper* stepper : th->getKinematics()->getSteppers()) {
        if (!stepper->isActiveAxis('z'))
            continue;
        if (std::find(addedSteppers_.begin(), addedSteppers_.end(),
                      stepper->getName()) != addedSteppers_.end())
            continue;
        addedSteppers_.push_back(stepper->getName());
        probe_->addStepper(stepper);
    }
}

Task<void> DescendToEndstopHelper::descendUntilTrigger(
    std::shared_ptr<GcodeCommand> gcmd)
{
    addZSteppers();
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    auto* phoming = lookupHoming(*printer_);
    if (!phoming)
        throw ConfigError("homing object not available");

    Coord pos = th->getPosition();
    if (pos.size() > 2)
        pos[2] = zMinPosition_;
    const double speed = paramHelper_->getProbeParams(gcmd.get()).probeSpeed;
    const bool checkMovement =
        alwaysCheckMovement_ ||
        !PrinterHoming::checkProbeFirstHome(*gcmd);
    const Coord ppos =
        co_await phoming->probingMove(*probe_, pos, speed, checkMovement);
    const ProbeResult res =
        createProbeResult(ppos, probeOffsets_->getOffsets());
    results_.push_back(res);
    co_return;
}

std::vector<ProbeResult> DescendToEndstopHelper::pullTriggerPositions()
{
    std::vector<ProbeResult> res = std::move(results_);
    results_.clear();
    return res;
}

// ---------------------------------------------------------------------------
// ProbeEndstopWrapper
// ---------------------------------------------------------------------------

void ProbeEndstopWrapper::MacroTemplate::runGcodeFromCommand()
{
    if (!gcm || name.empty())
        return;
    auto rendered = gcm->renderMacroTemplate(name, {}, ParamMap{}, "");
    if (!rendered)
        throw CommandError(rendered.error().message());
    gcode->runScriptFromCommand(*rendered);
}

ProbeEndstopWrapper::ProbeEndstopWrapper(
    ConfigWrapper& config, ProbeOffsetsHelper& probeOffsets,
    ProbeParameterHelper& paramHelper)
    : printer_(config.getPrinter())
{
    stowOnEachSample_ = config.getBoolOr("deactivate_on_each_sample", true)
                            .value_or(true);

    // activate_gcode / deactivate_gcode templates (upstream
    // gcode_macro.load_template(config, option, '')).
    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    auto* gcm = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (!gcm)
        throw ConfigError("gcode_macro support object has wrong type");
    auto* gcode = lookupGcode(*printer_);
    if (!gcode)
        throw ConfigError("gcode object not available");

    activateGcode_.gcm = gcm;
    activateGcode_.gcode = gcode;
    activateGcode_.name =
        gcm->loadTemplate(config, "activate_gcode", "");
    deactivateGcode_.gcm = gcm;
    deactivateGcode_.gcode = gcode;
    deactivateGcode_.name =
        gcm->loadTemplate(config, "deactivate_gcode", "");

    // Create an "endstop" object to handle the probe pin
    auto ppins = std::dynamic_pointer_cast<PrinterPins>(
        printer_->lookupObject("pins", nullptr));
    if (!ppins)
        throw ConfigError("pins object not available");
    pinEndstopOwner_ = ppins->setupPin("endstop", config.get("pin"));
    pinEndstop_ = dynamic_cast<IEndstop*>(pinEndstopOwner_.get());
    if (!pinEndstop_)
        throw ConfigError(
            "setup_pin('endstop') returned unexpected object type");

    // Probing via homing to endstop
    homingHelper_.emplace(config, pinEndstop_, pinEndstopOwner_,
                          probeOffsets, paramHelper);
    // multi probes state
    multi_ = MultiState::kOff;
}

std::function<Task<int>(double)> ProbeEndstopWrapper::queryEndstop() const
{
    IEndstop* es = pinEndstop_;
    return [es](double printTime) { return es->queryEndstop(printTime); };
}

void ProbeEndstopWrapper::raiseProbe()
{
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const Coord startPos = th->getPosition();
    deactivateGcode_.runGcodeFromCommand();
    if (!coord3Equal(th->getPosition(), startPos))
        throw CommandError(
            "Toolhead moved during probe deactivate_gcode script");
}

void ProbeEndstopWrapper::lowerProbe()
{
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const Coord startPos = th->getPosition();
    activateGcode_.runGcodeFromCommand();
    if (!coord3Equal(th->getPosition(), startPos))
        throw CommandError(
            "Toolhead moved during probe activate_gcode script");
}

void ProbeEndstopWrapper::startProbeSession(GcodeCommand& /*gcmd*/)
{
    homingHelper_->clearTriggerPositions();
    if (!stowOnEachSample_)
        multi_ = MultiState::kFirst;
}

void ProbeEndstopWrapper::probePrepare()
{
    if (multi_ == MultiState::kOff || multi_ == MultiState::kFirst) {
        lowerProbe();
        if (multi_ == MultiState::kFirst)
            multi_ = MultiState::kOn;
    }
}

void ProbeEndstopWrapper::probeFinish()
{
    if (multi_ == MultiState::kOff)
        raiseProbe();
}

Task<void> ProbeEndstopWrapper::runProbe(std::shared_ptr<GcodeCommand> gcmd)
{
    probePrepare();
    try
    {
        co_await homingHelper_->descendUntilTrigger(gcmd);
    }
    catch (const CommandError&)
    {
        probeFinish();
        throw;
    }
    probeFinish();
    co_return;
}

std::vector<ProbeResult> ProbeEndstopWrapper::pullProbedResults()
{
    return homingHelper_->pullTriggerPositions();
}

void ProbeEndstopWrapper::endProbeSession()
{
    homingHelper_->clearTriggerPositions();
    if (!stowOnEachSample_) {
        raiseProbe();
        multi_ = MultiState::kOff;
    }
}

// ---------------------------------------------------------------------------
// ProbeVirtualEndstop (upstream HomingViaProbeHelper)
// ---------------------------------------------------------------------------

ProbeVirtualEndstop::ProbeVirtualEndstop(
    Printer* printer, double positionEndstop,
    std::function<Task<int>(double)> queryEndstopCb)
    : PrinterObject(printer), positionEndstop_(positionEndstop),
      queryEndstopCb_(std::move(queryEndstopCb))
{
}

Completion<bool> ProbeVirtualEndstop::homeStart(double, double, int,
                                                double, bool)
{
    throw CommandError(
        "Internal error. Can't home via HomingViaProbeHelper.");
}

Task<double> ProbeVirtualEndstop::homeWait(double /*homeEndTime*/)
{
    throw CommandError(
        "Internal error. Can't home via HomingViaProbeHelper.");
    co_return 0.;
}

Task<int> ProbeVirtualEndstop::queryEndstop(double printTime)
{
    if (queryEndstopCb_)
        co_return co_await queryEndstopCb_(printTime);
    co_return 0;
}

std::shared_ptr<PrinterObject> ProbeVirtualEndstop::setupPin(
    const std::string& pinType, const PinParams& params)
{
    if (pinType != "endstop" || params.pin != "z_virtual_endstop")
        throw PinError(
            "Probe virtual endstop only useful as endstop pin");
    if (params.invert || params.pullup)
        throw PinError("Can not pullup/invert probe virtual endstop");
    return shared_from_this();
}

// ---------------------------------------------------------------------------
// SampleAveragingHelper (the probe_session object)
// ---------------------------------------------------------------------------

SampleAveragingHelper::SampleAveragingHelper(
    Printer& printer, ProbeParameterHelper& paramHelper,
    ProbeEndstopWrapper& hwSession)
    : printer_(&printer), paramHelper_(&paramHelper),
      hwSession_(&hwSession)
{
    // Upstream registers a gcode:command_error handler that ends any
    // in-progress hw session.
    printer_->registerEventHandler(
        "gcode:command_error",
        [this](const EventArgs&) {
            handleCommandError();
            return statusNull();
        });
}

void SampleAveragingHelper::handleCommandError()
{
    if (!hwSessionActive_)
        return;
    try
    {
        endProbeSession();
    }
    catch (...)
    {
        printer_->log("Multi-probe end");
    }
}

void SampleAveragingHelper::probeStateError()
{
    throw CommandError(
        "Internal probe error - start/end probe session mismatch");
}

SampleAveragingHelper& SampleAveragingHelper::startProbeSession(
    GcodeCommand& gcmd)
{
    if (hwSessionActive_)
        probeStateError();
    hwSession_->startProbeSession(gcmd);
    hwSessionActive_ = true;
    results_.clear();
    return *this;
}

Task<ProbeResult> SampleAveragingHelper::probe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const double curtime = printer_->reactor().monotonic();
    const StatusMap st = th->getStatus(curtime);
    std::string homedAxes;
    if (auto it = st.items.find("homed_axes"); it != st.items.end())
        homedAxes = statusAsString(it->second);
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

    // Allow axis_twist_compensation to update results.  Upstream sends
    // the live ProbeResult list through probe:update_results and reads
    // back results[0]; registered adjusters play that mutation role
    // here (StatusValue EventArgs cannot carry mutable objects).
    std::vector<ProbeResult> adjusted{epos};
    printer_->applyProbeResultAdjusters(adjusted);
    epos = adjusted.front();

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

    // Report results
    if (gcmd->command() != "G28")
        gcmd->responder()->respondInfo(
            std::format("probe: at {:.3f},{:.3f} bed will contact at "
                        "z={:.6f}",
                        epos.bedX, epos.bedY, epos.bedZ));
    co_return epos;
}

Task<void> SampleAveragingHelper::runProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    if (!hwSessionActive_)
        probeStateError();
    const ProbeParams params = paramHelper_->getProbeParams(gcmd.get());
    ToolHead* th = lookupToolHead(*printer_);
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
        // Probe position
        positions.push_back(co_await probe(gcmd));
        // Check samples tolerance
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
        // Retract
        if (positions.size() < sampleCount) {
            const double curZ =
                th->getPosition().size() > 2 ? th->getPosition()[2] : 0.;
            th->manualMove(
                {probex, probey, curZ + params.sampleRetractDist},
                params.liftSpeed);
        }
    }
    // Calculate result
    const ProbeResult epos =
        calcProbeZAveragingHelper(positions, params.samplesResult);
    results_.push_back(epos);
    co_return;
}

std::vector<ProbeResult> SampleAveragingHelper::pullProbedResults()
{
    std::vector<ProbeResult> res = std::move(results_);
    results_.clear();
    return res;
}

void SampleAveragingHelper::endProbeSession()
{
    if (!hwSessionActive_)
        probeStateError();
    results_.clear();
    hwSessionActive_ = false;
    hwSession_->endProbeSession();
}

Task<ProbeResult> runSingleProbe(PrinterProbe& probe,
                                 std::shared_ptr<GcodeCommand> gcmd)
{
    auto& session = probe.startProbeSession(*gcmd);
    co_await session.runProbe(gcmd);
    const auto results = session.pullProbedResults();
    if (results.empty())
        throw CommandError("Probe session returned no results");
    const ProbeResult pos = results.front();
    session.endProbeSession();
    co_return pos;
}

// ---------------------------------------------------------------------------
// ProbePointsHelper
// ---------------------------------------------------------------------------

ProbePointsHelper::ProbePointsHelper(
    ConfigWrapper& config, FinalizeCallback finalizeCallback,
    std::optional<std::vector<std::array<double, 2>>> defaultPoints)
    : printer_(config.getPrinter()),
      finalizeCallback_(std::move(finalizeCallback)),
      name_(config.getName())
{
    gcode_ = lookupGcode(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");

    // Read config settings
    if (!defaultPoints.has_value() ||
        config.getOr("points", std::nullopt).has_value()) {
        const auto lists = config.getLists("points", {",", "\n"}, 2);
        for (const auto& l : lists) {
            if (l.size() < 2)
                throw ConfigError(
                    "Unable to parse option 'points' in section '" +
                    name_ + "'");
            try
            {
                probePoints_.push_back(
                    {ConfigFile::parseFloat(l[0]),
                     ConfigFile::parseFloat(l[1])});
            }
            catch (const std::exception&)
            {
                throw ConfigError(
                    "Unable to parse option 'points' in section '" +
                    name_ + "'");
            }
        }
    }
    else
    {
        probePoints_ = *defaultPoints;
    }
    defaultHorizontalMoveZ_ =
        config.getFloatOr("horizontal_move_z", 5.).value_or(5.);
    speed_ = config.getFloatOr("speed", 50., std::nullopt, std::nullopt,
                               0., std::nullopt).value_or(50.);
    // Internal probing state
    liftSpeed_ = speed_;
    probeOffsets_ = {0., 0., 0.};
}

void ProbePointsHelper::minimumPoints(size_t n)
{
    if (probePoints_.size() < n)
        throw ConfigError(std::format(
            "Need at least {} probe points for {}", n, name_));
}

void ProbePointsHelper::updateProbePoints(
    const std::vector<std::array<double, 2>>& points, size_t minPoints)
{
    probePoints_ = points;
    minimumPoints(minPoints);
}

void ProbePointsHelper::move(
    const std::vector<std::optional<double>>& coord, double speed)
{
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    th->manualMove(coord, speed);
}

void ProbePointsHelper::raiseTool(bool isFirst)
{
    const double speed = isFirst ? speed_ : liftSpeed_;
    move({std::nullopt, std::nullopt, horizontalMoveZ_}, speed);
}

bool ProbePointsHelper::invokeCallback(
    const std::vector<ProbeResult>& results)
{
    // Flush lookahead queue
    ToolHead* th = lookupToolHead(*printer_);
    if (th)
        th->getLastMoveTime();
    // Invoke callback
    const std::string res = finalizeCallback_(results);
    return res != "retry";
}

void ProbePointsHelper::moveNext(size_t probeNum)
{
    // Move to next XY probe point
    std::array<double, 2> nextpos = probePoints_[probeNum];
    if (useOffsets_) {
        nextpos[0] -= probeOffsets_[0];
        nextpos[1] -= probeOffsets_[1];
    }
    move({nextpos[0], nextpos[1]}, speed_);
}

Task<void> ProbePointsHelper::startProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    verifyNoManualProbe(*printer_);
    // Lookup objects
    auto probeObj = printer_->lookupObject("probe", nullptr);
    auto* probe = probeObj ? dynamic_cast<PrinterProbe*>(probeObj.get())
                           : nullptr;
    std::string method = gcmd->get("METHOD", "automatic");
    for (char& c : method)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    const double defMoveZ = defaultHorizontalMoveZ_;
    horizontalMoveZ_ =
        gcmd->getFloat("HORIZONTAL_MOVE_Z", defMoveZ);
    if (!probe || method == "manual") {
        // Manual probe
        liftSpeed_ = speed_;
        probeOffsets_ = {0., 0., 0.};
        manualResults_.clear();
        manualProbeStart();
        co_return;
    }
    // Perform automatic probing
    liftSpeed_ = probe->getProbeParams(gcmd.get()).liftSpeed;
    probeOffsets_ = probe->getOffsets();
    if (horizontalMoveZ_ < probeOffsets_[2])
        throw CommandError(
            "horizontal_move_z can't be less than probe's z_offset");
    auto& session = probe->startProbeSession(*gcmd);
    size_t probeNum = 0;
    while (true) {
        raiseTool(probeNum == 0);
        if (probeNum >= probePoints_.size()) {
            const auto results = session.pullProbedResults();
            const bool done = invokeCallback(results);
            if (done)
                break;
            // Caller wants a "retry" - restart probing
            probeNum = 0;
        }
        moveNext(probeNum);
        co_await session.runProbe(gcmd);
        ++probeNum;
    }
    session.endProbeSession();
    co_return;
}

void ProbePointsHelper::manualProbeStart()
{
    raiseTool(manualResults_.empty());
    if (manualResults_.size() >= probePoints_.size()) {
        const bool done = invokeCallback(manualResults_);
        if (done)
            return;
        // Caller wants a "retry" - clear results and restart probing
        manualResults_.clear();
    }
    moveNext(manualResults_.size());
    auto gcmd = gcode_->createGcodeCommand("", "", ParamMap{});
    ManualProbeHelper::create(
        *printer_, gcmd,
        [this](const std::optional<ProbeResult>& mpresult) {
            manualProbeFinalize(mpresult);
        });
}

void ProbePointsHelper::manualProbeFinalize(
    const std::optional<ProbeResult>& mpresult)
{
    if (!mpresult)
        return;
    manualResults_.push_back(*mpresult);
    manualProbeStart();
}

// ---------------------------------------------------------------------------
// ProbeCommandHelper
// ---------------------------------------------------------------------------

ProbeCommandHelper::ProbeCommandHelper(
    ConfigWrapper& config, PrinterProbe* probe,
    std::function<Task<int>(double)> queryEndstop)
    : printer_(config.getPrinter()), probe_(probe),
      queryEndstop_(std::move(queryEndstop))
{
    name_ = config.getName();
    gcode_ = lookupGcode(*printer_);
    if (!gcode_)
        throw ConfigError("gcode object not available");

    auto scheduleCmd = [this](const std::string& cmd,
                              Task<void> (ProbeCommandHelper::*body)(
                                  std::shared_ptr<GcodeCommand>),
                              bool whenNotReady, std::optional<std::string> desc) {
        // Upstream probe commands run synchronously inside the gcode
        // dispatch, so the command stream waits for the probe session to
        // finish before the next line is processed.  Registering them as
        // async commands preserves that serialization — a detached
        // schedule() would let later commands (e.g. QUERY_PROBE) interleave
        // into the active probe session.
        gcode_->registerAsyncCommand(
            cmd,
            [this, body](GcodeCommand& gcmd) -> Task<void> {
                auto durable = durableGcmd(*gcode_, gcmd);
                const std::string cmdName = gcmd.command();
                // Return the Task rather than co_awaiting here: a
                // coroutine lambda trips a GCC gimplify ICE.
                return runGuarded((this->*body)(durable), *printer_,
                                  *gcode_, cmdName);
            },
            whenNotReady, desc);
    };

    // QUERY_PROBE command
    scheduleCmd("QUERY_PROBE", &ProbeCommandHelper::cmdQueryProbe, false,
                "Return the status of the z-probe");
    // PROBE command
    scheduleCmd("PROBE", &ProbeCommandHelper::cmdProbe, false,
                "Probe Z-height at current XY position");
    // PROBE_CALIBRATE command (can_set_z_offset always true here)
    scheduleCmd("PROBE_CALIBRATE", &ProbeCommandHelper::cmdProbeCalibrate,
                false, "Calibrate the probe's z_offset");
    // Other commands
    scheduleCmd("PROBE_ACCURACY", &ProbeCommandHelper::cmdProbeAccuracy,
                false, "Probe Z-height accuracy at current XY position");
    scheduleCmd("Z_OFFSET_APPLY_PROBE",
                &ProbeCommandHelper::cmdZOffsetApplyProbe, false,
                "Adjust the probe's z_offset");
}

StatusMap ProbeCommandHelper::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["name"] = statusString(name_);
    out.items["last_query"] = statusInt(lastQuery_);
    {
        StatusList l;
        for (double v : lastProbePosition_)
            l.items.push_back(statusDouble(v));
        out.items["last_probe_position"] = statusArray(std::move(l));
    }
    out.items["last_z_result"] = statusDouble(lastZResult_);
    return out;
}

Task<void> ProbeCommandHelper::cmdQueryProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    if (!queryEndstop_) {
        throw CommandError("Probe does not support QUERY_PROBE");
    }
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    const double printTime = th->getLastMoveTime();
    const int res = co_await queryEndstop_(printTime);
    lastQuery_ = res;
    gcmd->responder()->respondInfo(
        std::string("probe: ") + (res ? "TRIGGERED" : "open"));
    co_return;
}

Task<void> ProbeCommandHelper::cmdProbe(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const ProbeResult pos = co_await runSingleProbe(*probe_, gcmd);
    gcmd->responder()->respondInfo(
        std::format("Result: at {:.3f},{:.3f} estimate contact at "
                    "z={:.6f}",
                    pos.bedX, pos.bedY, pos.bedZ));
    lastProbePosition_ = {pos.bedX, pos.bedY, pos.bedZ};
    const auto offsets = probe_->getOffsets();
    lastZResult_ = pos.bedZ + offsets[2]; // Deprecated
    co_return;
}

void ProbeCommandHelper::probeCalibrateFinalize(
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

Task<void> ProbeCommandHelper::cmdProbeCalibrate(
    std::shared_ptr<GcodeCommand> gcmd)
{
    verifyNoManualProbe(*printer_);
    const ProbeParams params = probe_->getProbeParams(gcmd.get());
    // Perform initial probe
    const ProbeResult ppos = co_await runSingleProbe(*probe_, gcmd);
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    // Move away from the bed
    Coord curpos = th->getPosition();
    if (curpos.size() > 2)
        curpos[2] += 5.;
    th->manualMove(toMoveCoord(curpos), params.liftSpeed);
    // Move the nozzle over the probe point
    if (curpos.size() > 0)
        curpos[0] = ppos.bedX;
    if (curpos.size() > 1)
        curpos[1] = ppos.bedY;
    th->manualMove(toMoveCoord(curpos), params.probeSpeed);
    // Start manual probe
    probeCalibrateInfo_ = {ppos, probe_->getOffsets()};
    ManualProbeHelper::create(
        *printer_, gcmd,
        [this](const std::optional<ProbeResult>& r) {
            probeCalibrateFinalize(r);
        });
    co_return;
}

Task<void> ProbeCommandHelper::cmdProbeAccuracy(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const ProbeParams params = probe_->getProbeParams(gcmd.get());
    const int sampleCount =
        static_cast<int>(gcmd->getInt("SAMPLES", 10, 1, std::nullopt));
    ToolHead* th = lookupToolHead(*printer_);
    if (!th)
        throw ConfigError("toolhead object not available");
    GcodeDispatch* gcode = gcode_;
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
    // Create dummy gcmd with SAMPLES=1
    ParamMap foParams = gcmd->params();
    foParams.set("SAMPLES", "1");
    auto foGcmd = gcode->createGcodeCommand("", "", foParams);
    // Probe bed sample_count times
    auto& session = probe_->startProbeSession(*foGcmd);
    for (int probeNum = 0; probeNum < sampleCount; ++probeNum) {
        // Probe position
        co_await session.runProbe(foGcmd);
        // Retract
        const double liftZ =
            (th->getPosition().size() > 2 ? th->getPosition()[2] : 0.) +
            params.sampleRetractDist;
        th->manualMove({startPos.size() > 0 ? startPos[0] : 0.,
                        startPos.size() > 1 ? startPos[1] : 0., liftZ},
                       params.liftSpeed);
    }
    const auto positions = session.pullProbedResults();
    session.endProbeSession();
    // Calculate maximum, minimum and average values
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
    // calculate the standard deviation
    double deviationSum = 0;
    for (const auto& p : positions)
        deviationSum += std::pow(p.bedZ - avgValue, 2.);
    const double sigma =
        std::pow(deviationSum / positions.size(), 0.5);
    // Show information
    responder->respondInfo(
        std::format("probe accuracy results: maximum {:.6f}, "
                    "minimum {:.6f}, range {:.6f}, "
                    "average {:.6f}, median {:.6f}, "
                    "standard deviation {:.6f}",
                    maxValue, minValue, rangeValue, avgValue, median,
                    sigma));
    co_return;
}

Task<void> ProbeCommandHelper::cmdZOffsetApplyProbe(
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
    const double zOffset = probe_->getOffsets()[2];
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

// ---------------------------------------------------------------------------
// PrinterProbe
// ---------------------------------------------------------------------------

PrinterProbe::PrinterProbe(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter()),
      probeOffsets_(config), paramHelper_(config)
{
    mcuProbe_ = std::make_unique<ProbeEndstopWrapper>(
        config, probeOffsets_, paramHelper_);
    probeSession_ = std::make_unique<SampleAveragingHelper>(
        *printer_, paramHelper_, *mcuProbe_);
    cmdHelper_ = std::make_unique<ProbeCommandHelper>(
        config, this, mcuProbe_->queryEndstop());
    // HomingViaProbeHelper: register the 'probe' pin chip whose
    // z_virtual_endstop setup_pin returns the virtual endstop.
    virtualEndstop_ = std::make_shared<ProbeVirtualEndstop>(
        printer_, probeOffsets_.getOffsets()[2],
        mcuProbe_->queryEndstop());
    auto ppins = std::dynamic_pointer_cast<PrinterPins>(
        printer_->lookupObject("pins", nullptr));
    if (!ppins)
        throw ConfigError("pins object not available");
    ppins->registerChip("probe", virtualEndstop_.get());
}

StatusMap PrinterProbe::getStatus(double eventtime)
{
    return cmdHelper_->getStatus(eventtime);
}

ProbeParams PrinterProbe::getProbeParams(const GcodeCommand* gcmd) const
{
    return paramHelper_.getProbeParams(gcmd);
}

const std::array<double, 3>& PrinterProbe::getOffsets() const
{
    return probeOffsets_.getOffsets();
}

SampleAveragingHelper& PrinterProbe::startProbeSession(GcodeCommand& gcmd)
{
    return probeSession_->startProbeSession(gcmd);
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerProbeModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "probe", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterProbe>(config);
        });
}

} // namespace tether::klipper::host
