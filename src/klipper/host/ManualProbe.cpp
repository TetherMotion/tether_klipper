// SPDX-License-Identifier: Apache-2.0 OR MIT
// ManualProbe.cpp — master port of klippy/extras/manual_probe.py (KLIPPY-036)

#include "tether/klipper/host/ManualProbe.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp"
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

std::string lowerAscii(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

/// Last whitespace-separated word of a section name (upstream
/// `name.split()[-1].strip()`).
std::string lastWord(const std::string& s)
{
    const size_t end = s.find_last_not_of(" \t\n\r\f\v");
    if (end == std::string::npos)
        return {};
    const size_t begin = s.find_last_of(" \t\n\r\f\v", end);
    return s.substr(begin == std::string::npos ? 0 : begin + 1,
                    end - (begin == std::string::npos ? 0 : begin + 1) + 1);
}

/// Upstream bisect.bisect_left on a sorted vector<double>.
size_t bisectLeft(const std::vector<double>& v, double x)
{
    return static_cast<size_t>(
        std::lower_bound(v.begin(), v.end(), x) - v.begin());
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

} // namespace

// ---------------------------------------------------------------------------
// Free helpers (upstream module-level functions)
// ---------------------------------------------------------------------------

ProbeResult createProbeResult(const Coord& testPos,
                              const std::array<double, 3>& offsets)
{
    const double xOffset = offsets[0], yOffset = offsets[1],
                 zOffset = offsets[2];
    return ProbeResult{testPos[0] + xOffset, testPos[1] + yOffset,
                       testPos[2] - zOffset,
                       testPos[0], testPos[1], testPos[2]};
}

std::optional<ConfigWrapper> lookupZEndstopConfig(ConfigWrapper& config)
{
    if (config.hasSection("stepper_z"))
        return config.getSection("stepper_z");
    for (auto& cconfig : config.getPrefixSections("carriage ")) {
        const std::string carriageName = lastWord(cconfig.getName());
        const std::string axisName =
            cconfig.getOr("axis", carriageName, false).value_or(carriageName);
        if (axisName == "z")
            return cconfig;
    }
    return std::nullopt;
}

void verifyNoManualProbe(Printer& printer)
{
    auto* gcode = lookupGcode(printer);
    if (!gcode)
        throw ConfigError("gcode object not available");
    // Upstream probes for an already-registered ACCEPT command via a
    // config_error on duplicate registration.
    try
    {
        gcode->registerCommand("ACCEPT",
                               [](GcodeCommand&) {}, false, std::nullopt);
    }
    catch (const ConfigError&)
    {
        throw CommandError(
            "Already in a manual Z probe. Use ABORT to abort it.");
    }
    gcode->registerCommand("ACCEPT", GcodeHandler{});
}

// ---------------------------------------------------------------------------
// ManualProbe (upstream ManualProbe)
// ---------------------------------------------------------------------------

ManualProbe::ManualProbe(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), printer_(config.getPrinter())
{
    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("gcode object not available");
    gcodeMove_ = dynamic_cast<GCodeMove*>(
        printer_->loadObject(config, "gcode_move").get());
    if (!gcodeMove_)
        throw ConfigError("gcode_move object has wrong type");

    gcode_->registerCommand(
        "MANUAL_PROBE",
        [this](GcodeCommand& gcmd) {
            auto durable = gcode_->createGcodeCommand(
                gcmd.command(), gcmd.commandLine(), gcmd.params());
            ManualProbeHelper::create(*printer_, durable,
                                      [this](const auto& r) {
                                          manualProbeFinalize(r);
                                      });
        },
        false, "Start manual probe helper script");

    // Endstop value for cartesian printers with separate Z axis
    auto zconfig = lookupZEndstopConfig(config);
    if (zconfig) {
        zPositionEndstop_ = zconfig->getFloatOr(
            "position_endstop", std::nullopt, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, false);
        zEndstopConfigName_ = zconfig->getName();
    }
    else
    {
        zPositionEndstop_ = std::nullopt;
        zEndstopConfigName_ = std::nullopt;
    }
    // Endstop values for linear delta printers with vertical A,B,C towers
    auto getTowerEndstop = [&config](const char* section)
        -> std::optional<double> {
        return config.getSection(section).getFloatOr(
            "position_endstop", std::nullopt, std::nullopt, std::nullopt,
            std::nullopt, std::nullopt, false);
    };
    aPositionEndstop_ = getTowerEndstop("stepper_a");
    bPositionEndstop_ = getTowerEndstop("stepper_b");
    cPositionEndstop_ = getTowerEndstop("stepper_c");

    // Conditionally register appropriate commands depending on printer
    if (zPositionEndstop_.has_value()) {
        gcode_->registerCommand(
            "Z_ENDSTOP_CALIBRATE",
            [this](GcodeCommand& gcmd) {
                auto durable = gcode_->createGcodeCommand(
                    gcmd.command(), gcmd.commandLine(), gcmd.params());
                ManualProbeHelper::create(*printer_, durable,
                                          [this](const auto& r) {
                                              zEndstopFinalize(r);
                                          });
            },
            false, "Calibrate a Z endstop");
        gcode_->registerCommand(
            "Z_OFFSET_APPLY_ENDSTOP",
            [this](GcodeCommand& gcmd) { cmdZOffsetApplyEndstop(gcmd); },
            false, "Adjust the z endstop_position");
    }
    // Linear delta printers with A,B,C towers
    if (config.getSection("printer").get("kinematics") == "delta") {
        gcode_->registerCommand(
            "Z_OFFSET_APPLY_ENDSTOP",
            [this](GcodeCommand& gcmd) {
                cmdZOffsetApplyDeltaEndstops(gcmd);
            },
            false, "Adjust the z endstop_position");
    }
    resetStatus();
}

void ManualProbe::registerManualMethod(const std::string& key,
                                       ManualProbeMethod callback)
{
    if (callback)
        manualMethods_[key] = std::move(callback);
    else
        manualMethods_.erase(key);
}

ManualProbeMethod ManualProbe::getManualMethod(const std::string& key)
{
    auto it = manualMethods_.find(key);
    if (it == manualMethods_.end())
        throw CommandError("Not supported manual method");
    return it->second;
}

void ManualProbe::registerManualMethodTask(
    const std::string& key, ManualProbeMethodTask callback)
{
    if (callback)
        manualMethodTasks_[key] = std::move(callback);
    else
        manualMethodTasks_.erase(key);
}

ManualProbeMethodTask ManualProbe::getManualMethodTask(
    const std::string& key)
{
    auto it = manualMethodTasks_.find(key);
    if (it == manualMethodTasks_.end())
        return {};
    return it->second;
}

void ManualProbe::resetStatus()
{
    statusActive_ = false;
    statusZ_ = statusZLower_ = statusZUpper_ = std::nullopt;
}

void ManualProbe::setStatus(bool isActive, std::optional<double> zPosition,
                            std::optional<double> zLower,
                            std::optional<double> zUpper)
{
    statusActive_ = isActive;
    statusZ_ = zPosition;
    statusZLower_ = zLower;
    statusZUpper_ = zUpper;
}

StatusMap ManualProbe::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["is_active"] = statusBool(statusActive_);
    out.items["z_position"] =
        statusZ_ ? statusDouble(*statusZ_) : statusNull();
    out.items["z_position_lower"] =
        statusZLower_ ? statusDouble(*statusZLower_) : statusNull();
    out.items["z_position_upper"] =
        statusZUpper_ ? statusDouble(*statusZUpper_) : statusNull();
    return out;
}

void ManualProbe::manualProbeFinalize(
    const std::optional<ProbeResult>& mpresult)
{
    if (mpresult)
        gcode_->respondInfo(
            std::format("Z position is {:.3f}", mpresult->bedZ));
}

void ManualProbe::zEndstopFinalize(
    const std::optional<ProbeResult>& mpresult)
{
    if (!mpresult)
        return;
    const double zPos = *zPositionEndstop_ - mpresult->bedZ;
    gcode_->respondInfo(
        std::format("{}: position_endstop: {:.3f}\n"
                    "The SAVE_CONFIG command will update the printer "
                    "config file\n"
                    "with the above and restart the printer.",
                    *zEndstopConfigName_, zPos));
    if (auto config = printer_->configObject())
        config->autosave().set(*zEndstopConfigName_, "position_endstop",
                               std::format("{:.3f}", zPos));
}

void ManualProbe::cmdZOffsetApplyEndstop(GcodeCommand& gcmd)
{
    (void)gcmd;
    const Coord& homing = gcodeMove_->homingPosition();
    const double offset = homing.size() > 2 ? homing[2] : 0.;
    auto config = printer_->configObject();
    if (offset == 0.) {
        gcode_->respondInfo("Nothing to do: Z Offset is 0");
        return;
    }
    const double newCalibrate = *zPositionEndstop_ - offset;
    gcode_->respondInfo(
        std::format("{}: position_endstop: {:.3f}\n"
                    "The SAVE_CONFIG command will update the printer "
                    "config file\n"
                    "with the above and restart the printer.",
                    *zEndstopConfigName_, newCalibrate));
    if (config)
        config->autosave().set(*zEndstopConfigName_, "position_endstop",
                               std::format("{:.3f}", newCalibrate));
}

void ManualProbe::cmdZOffsetApplyDeltaEndstops(GcodeCommand& gcmd)
{
    (void)gcmd;
    const Coord& homing = gcodeMove_->homingPosition();
    const double offset = homing.size() > 2 ? homing[2] : 0.;
    auto config = printer_->configObject();
    if (offset == 0.) {
        gcode_->respondInfo("Nothing to do: Z Offset is 0");
        return;
    }
    const double newA = *aPositionEndstop_ - offset;
    const double newB = *bPositionEndstop_ - offset;
    const double newC = *cPositionEndstop_ - offset;
    gcode_->respondInfo(
        std::format("stepper_a: position_endstop: {:.3f}\n"
                    "stepper_b: position_endstop: {:.3f}\n"
                    "stepper_c: position_endstop: {:.3f}\n"
                    "The SAVE_CONFIG command will update the printer "
                    "config file\n"
                    "with the above and restart the printer.",
                    newA, newB, newC));
    if (config) {
        config->autosave().set("stepper_a", "position_endstop",
                               std::format("{:.3f}", newA));
        config->autosave().set("stepper_b", "position_endstop",
                               std::format("{:.3f}", newB));
        config->autosave().set("stepper_c", "position_endstop",
                               std::format("{:.3f}", newC));
    }
}

// ---------------------------------------------------------------------------
// AutoProbeHelper (upstream AutoProbeHelper)
// ---------------------------------------------------------------------------

AutoProbeHelper::AutoProbeHelper(
    Printer& printer, ManualProbeMethod probeCallback,
    std::shared_ptr<GcodeCommand> gcmd,
    ManualProbeFinalize finalizeCallback,
    ManualProbeMethodTask taskCallback)
    : printer_(&printer), probeCallback_(std::move(probeCallback)),
      taskCallback_(std::move(taskCallback)), gcmd_(std::move(gcmd)),
      finalizeCallback_(std::move(finalizeCallback))
{
    gcode_ = lookupGcode(printer);
    if (!gcode_)
        throw ConfigError("gcode object not available");
}

void AutoProbeHelper::start(const std::shared_ptr<AutoProbeHelper>& self)
{
    selfWeak_ = self;
    gcode_->registerCommand(
        "NEXT", [self](GcodeCommand& g) { self->cmdNext(g); });
    gcode_->registerCommand(
        "ACCEPT", [self](GcodeCommand& g) { self->cmdAccept(g); });
}

void AutoProbeHelper::cmdNext(GcodeCommand& /*gcmd*/)
{
    gcode_->registerCommand("NEXT", GcodeHandler{});
    if (taskCallback_) {
        // Coroutine method (e.g. probe_eddy_current "tap"): run it to
        // completion, then let driveProbe dispatch ACCEPT — preserving
        // upstream's serialized NEXT-then-ACCEPT ordering.
        auto self = selfWeak_.lock();
        if (!self) {
            pos_ = std::nullopt;
            return;
        }
        asyncProbe_ = true;
        self->probeTask_ = taskCallback_(*gcmd_);
        auto driver = self->driveProbe(self);
        auto obj = printer_->lookupObject("manual_probe", nullptr);
        auto* mp = obj ? dynamic_cast<ManualProbe*>(obj.get()) : nullptr;
        if (mp)
            mp->addPendingTask(std::move(driver));
        else
            driver.detach();
        return;
    }
    pos_ = probeCallback_(*gcmd_);
}

Task<void> AutoProbeHelper::driveProbe(
    std::shared_ptr<AutoProbeHelper> self)
{
    try
    {
        self->pos_ = co_await self->probeTask_;
    }
    catch (const std::exception& e)
    {
        // Upstream surfaces the method's command_error on the NEXT
        // dispatch; here NEXT already returned, so log and finalize
        // with a null result (same as an aborted manual probe).
        self->printer_->log(std::string("manual probe method failed: ") +
                            e.what());
        self->pos_ = std::nullopt;
    }
    try
    {
        self->gcode_->runScriptFromCommand("ACCEPT");
    }
    // Necessary error output happened inside run_script
    catch (const CommandError&)
    {
    }
    co_return;
}

void AutoProbeHelper::cmdAccept(GcodeCommand& /*gcmd*/)
{
    gcode_->registerCommand("ACCEPT", GcodeHandler{});
    finalizeCallback_(pos_);
}

void AutoProbeHelper::callback()
{
    try
    {
        gcode_->runScriptFromCommand("NEXT");
    }
    // Necessary error output happened inside run_script
    catch (const CommandError&)
    {
    }
    try
    {
        gcode_->runScriptFromCommand("ACCEPT");
    }
    catch (const CommandError&)
    {
    }
}

// ---------------------------------------------------------------------------
// ManualProbeHelper (upstream ManualProbeHelper)
// ---------------------------------------------------------------------------

std::shared_ptr<ManualProbeHelper> ManualProbeHelper::create(
    Printer& printer, std::shared_ptr<GcodeCommand> gcmd,
    ManualProbeFinalize finalizeCallback)
{
    auto self = std::shared_ptr<ManualProbeHelper>(
        new ManualProbeHelper(printer, std::move(gcmd),
                              std::move(finalizeCallback)));
    self->start(self);
    return self;
}

ManualProbeHelper::ManualProbeHelper(
    Printer& printer, std::shared_ptr<GcodeCommand> gcmd,
    ManualProbeFinalize finalizeCallback)
    : printer_(&printer), finalizeCallback_(std::move(finalizeCallback)),
      gcmd_(std::move(gcmd))
{
    gcode_ = lookupGcode(printer);
    toolhead_ = lookupToolHead(printer);
    if (!gcode_ || !toolhead_)
        throw ConfigError("manual_probe requires 'gcode' and 'toolhead'");
    auto mpObj = printer.lookupObject("manual_probe", nullptr);
    manualProbe_ = mpObj ? dynamic_cast<ManualProbe*>(mpObj.get())
                         : nullptr;
    if (!manualProbe_)
        throw ConfigError("manual_probe object has wrong type");
    speed_ = gcmd_->getFloat("SPEED", 5.);
    // Upstream __init__ tail: verify_no_manual_probe then method dispatch.
    verifyNoManualProbe(printer);
    method_ = lowerAscii(gcmd_->get("MANUAL_METHOD", "manual"));
}

void ManualProbeHelper::start(const std::shared_ptr<ManualProbeHelper>& self)
{
    if (method_ != "manual") {
        // AutoProbeHelper path: NEXT+ACCEPT drive a registered method.
        // Coroutine methods (ManualProbeMethodTask) are preferred when
        // both registrations exist for the same key.
        ManualProbeMethodTask taskCallback =
            manualProbe_->getManualMethodTask(method_);
        ManualProbeMethod callback;
        if (!taskCallback)
            callback = manualProbe_->getManualMethod(method_);
        auto aph = std::make_shared<AutoProbeHelper>(
            *printer_, std::move(callback), gcmd_, finalizeCallback_,
            std::move(taskCallback));
        aph->start(aph);
        printer_->reactor().registerCallback(
            [aph](double /*eventtime*/) { aph->callback(); });
        return;
    }
    registerManualCommands(self);
    gcode_->respondInfo(
        "Starting manual Z probe. Use TESTZ to adjust position.\n"
        "Finish with ACCEPT or ABORT command.");
    startPosition_ = toolhead_->getPosition();
    reportZStatus();
}

void ManualProbeHelper::registerManualCommands(
    const std::shared_ptr<ManualProbeHelper>& self)
{
    gcode_->registerCommand(
        "ACCEPT",
        [self](GcodeCommand& g) { self->cmdAccept(g); },
        false, "Accept the current Z position");
    gcode_->registerCommand(
        "NEXT", [self](GcodeCommand& g) { self->cmdAccept(g); });
    gcode_->registerCommand(
        "ABORT",
        [self](GcodeCommand& g) { self->cmdAbort(g); },
        false, "Abort manual Z probing tool");
    gcode_->registerCommand(
        "TESTZ",
        [self](GcodeCommand& g) { self->cmdTestZ(g); },
        false, "Move to new Z height");
}

Coord ManualProbeHelper::getKinematicsPos()
{
    const Coord toolheadPos = toolhead_->getPosition();
    if (lastToolheadPos_ && *lastToolheadPos_ == toolheadPos)
        return *lastKinematicsPos_;
    toolhead_->flushStepGeneration();
    Kinematics* kin = toolhead_->getKinematics();
    StepperPositions kinSpos;
    for (MCUStepper* s : kin->getSteppers())
        kinSpos[s->getName()] = s->getCommandedPosition();
    const Coord kinPos = kin->calcPosition(kinSpos);
    lastToolheadPos_ = toolheadPos;
    lastKinematicsPos_ = kinPos;
    return kinPos;
}

void ManualProbeHelper::moveZ(double zPos)
{
    const Coord curpos = toolhead_->getPosition();
    try
    {
        const double zBobPos = zPos + 0.500;
        if (curpos.size() > 2 && curpos[2] < zBobPos)
            toolhead_->manualMove(
                {std::nullopt, std::nullopt, zBobPos}, speed_);
        toolhead_->manualMove({std::nullopt, std::nullopt, zPos}, speed_);
    }
    catch (const CommandError&)
    {
        finalize(false);
        throw;
    }
}

void ManualProbeHelper::reportZStatus(bool warnNoChange,
                                      std::optional<double> prevPos)
{
    // Get position
    const Coord kinPos = getKinematicsPos();
    const double zPos = kinPos.size() > 2 ? kinPos[2] : 0.;
    if (warnNoChange && prevPos && zPos == *prevPos)
        gcode_->respondInfo(
            "WARNING: No change in position (reached stepper "
            "resolution)");
    // Find recent positions that were tested
    const auto& pp = pastPositions_;
    const size_t nextPos = bisectLeft(pp, zPos);
    const int64_t prevPosIdx = static_cast<int64_t>(nextPos) - 1;
    size_t nextPosIdx = nextPos;
    if (nextPosIdx < pp.size() && pp[nextPosIdx] == zPos)
        ++nextPosIdx;
    std::optional<double> prevPosVal, nextPosVal;
    std::string prevStr = "??????", nextStr = "??????";
    if (prevPosIdx >= 0) {
        prevPosVal = pp[static_cast<size_t>(prevPosIdx)];
        prevStr = std::format("{:.3f}", *prevPosVal);
    }
    if (nextPosIdx < pp.size()) {
        nextPosVal = pp[nextPosIdx];
        nextStr = std::format("{:.3f}", *nextPosVal);
    }
    manualProbe_->setStatus(true, zPos, prevPosVal, nextPosVal);
    // Find recent positions
    gcode_->respondInfo(
        std::format("Z position: {} --> {:.3f} <-- {}", prevStr, zPos,
                    nextStr));
}

void ManualProbeHelper::cmdAccept(GcodeCommand& /*gcmd*/)
{
    const Coord pos = toolhead_->getPosition();
    const Coord& startPos = startPosition_;
    const bool xySame =
        pos.size() >= 2 && startPos.size() >= 2 && pos[0] == startPos[0] &&
        pos[1] == startPos[1];
    const bool zBelow =
        pos.size() > 2 && startPos.size() > 2 && pos[2] < startPos[2];
    if (!xySame || !zBelow) {
        gcode_->respondInfo(
            "Manual probe failed! Use TESTZ commands to position the\n"
            "nozzle prior to running ACCEPT.");
        finalize(false);
        return;
    }
    finalize(true);
}

void ManualProbeHelper::cmdAbort(GcodeCommand& /*gcmd*/)
{
    finalize(false);
}

void ManualProbeHelper::cmdTestZ(GcodeCommand& gcmd)
{
    // Store current position for later reference
    const Coord kinPos = getKinematicsPos();
    const double zPos = kinPos.size() > 2 ? kinPos[2] : 0.;
    auto& pp = pastPositions_;
    const size_t insertPos = bisectLeft(pp, zPos);
    if (insertPos >= pp.size() || pp[insertPos] != zPos)
        pp.insert(pp.begin() + static_cast<std::ptrdiff_t>(insertPos),
                  zPos);
    // Determine next position to move to
    const std::string req = gcmd.get("Z");
    double nextZPos;
    if (req == "+" || req == "++") {
        double checkZ = 9999999999999.9;
        if (insertPos + 1 < pp.size())
            checkZ = pp[insertPos + 1];
        if (req == "+")
            checkZ = (checkZ + zPos) / 2.;
        nextZPos = std::min(checkZ, zPos + 0.200);
    }
    else if (req == "-" || req == "--") {
        double checkZ = -9999999999999.9;
        if (insertPos > 0)
            checkZ = pp[insertPos - 1];
        if (req == "-")
            checkZ = (checkZ + zPos) / 2.;
        nextZPos = std::max(checkZ, zPos - 0.200);
    }
    else
    {
        nextZPos = zPos + gcmd.getFloat("Z");
    }
    // Move to given position and report it
    moveZ(nextZPos);
    reportZStatus(nextZPos != zPos, zPos);
}

void ManualProbeHelper::finalize(bool success)
{
    manualProbe_->resetStatus();
    gcode_->registerCommand("ACCEPT", GcodeHandler{});
    gcode_->registerCommand("NEXT", GcodeHandler{});
    gcode_->registerCommand("ABORT", GcodeHandler{});
    gcode_->registerCommand("TESTZ", GcodeHandler{});
    std::optional<ProbeResult> mpresult;
    if (success) {
        const Coord kinPos = getKinematicsPos();
        mpresult = createProbeResult(kinPos);
    }
    finalizeCallback_(mpresult);
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerManualProbeModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "manual_probe", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<ManualProbe>(config);
        });
}

} // namespace tether::klipper::host
