// TmcDriver.cpp — port of the driver-agnostic machinery in upstream
// klippy/extras/tmc.py (pinned Klipper commit ce7002b):
// TMCErrorCheck, TMCStallguardDump, TMCVirtualPinHelper, TMCCommandHelper,
// the config helpers, the four current helpers, and the TmcDriver object
// returned by every tmc* module.

#include "tether/klipper/host/TmcDriver.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/host/StepperEnable.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream `' '.join(config.get_name().split()[1:])`.
std::string stepperNameFromConfig(const ConfigWrapper& config)
{
    const std::string& full = config.getName();
    const auto pos = full.find(' ');
    if (pos == std::string::npos)
        return {};
    return full.substr(pos + 1);
}

/// Upstream `config.get_name().split()[-1]`.
std::string lastNameWord(const ConfigWrapper& config)
{
    const std::string& full = config.getName();
    const auto pos = full.find_last_of(' ');
    return pos == std::string::npos ? full : full.substr(pos + 1);
}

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

ForceMove* lookupForceMove(Printer& printer)
{
    auto obj = printer.lookupObject("force_move", nullptr);
    return obj ? dynamic_cast<ForceMove*>(obj.get()) : nullptr;
}

PrinterHeaters* lookupHeaters(Printer& printer)
{
    auto obj = printer.lookupObject("heaters", nullptr);
    return obj ? dynamic_cast<PrinterHeaters*>(obj.get()) : nullptr;
}

/// Read an optional string argument out of EventArgs (upstream passes the
/// stepper object; the host sends its name as a StatusValue string).
std::optional<std::string> eventArgString(const EventArgs& args, size_t i)
{
    if (i >= args.size())
        return std::nullopt;
    if (const auto* s = std::get_if<std::string>(&args[i].data))
        return *s;
    return std::nullopt;
}

/// Durable copy of a live gcode command for reactor Tasks
/// (same helper shape as BedLeveling.cpp).
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& msg)
{
    printer.log(msg);
    gcode.respondInfo(msg, false);
    gcode.respondRaw("!! " + msg);
    printer.sendEvent("gcode:command_error");
}

/// Await @p task inside a fire-and-forget reactor Task, mapping
/// exceptions onto the synchronous-dispatcher error paths
/// (same mapping as BedLeveling.cpp's runGuarded).
Task<void> runGuardedDump(Task<void> task, Printer& printer,
                          GcodeDispatch& gcode)
{
    try {
        co_await task;
        co_return;
    } catch (const CommandError& e) {
        reportAsyncCommandError(printer, gcode, e.what());
        co_return;
    } catch (const std::exception& e) {
        const std::string full =
            "Internal error on command:\"DUMP_TMC\"";
        printer.log(full);
        printer.invokeShutdown(full);
        printer.log(e.what());
        reportAsyncCommandError(printer, gcode, e.what());
        co_return;
    }
}

/// Presence check for an optional gcode parameter (upstream
/// `gcmd.get_float('X', None)` / `gcmd.get_int('X', None)`).
bool hasParam(const GcodeCommand& gcmd, const std::string& name)
{
    return gcmd.params().find(name) != nullptr;
}

} // namespace

// ---------------------------------------------------------------------------
// Tmc2130CurrentHelper (upstream tmc2130.TMCCurrentHelper)
// ---------------------------------------------------------------------------

Tmc2130CurrentHelper::Tmc2130CurrentHelper(ConfigWrapper& config,
                                           TmcDevice& mcuTmc,
                                           TmcFieldHelper& fields)
    : mcuTmc_(&mcuTmc)
    , fields_(&fields)
{
    // upstream: getfloat('run_current', above=0., maxval=MAX_CURRENT)
    const double runCurrent = config.getFloat(
        "run_current", std::nullopt, kMaxCurrent, 0.);
    // upstream: getfloat('hold_current', MAX_CURRENT, above=0., maxval=..)
    const double holdCurrent =
        config.getFloatOr("hold_current", kMaxCurrent, std::nullopt,
                          kMaxCurrent, 0.)
            .value_or(kMaxCurrent);
    reqHoldCurrent_ = holdCurrent;
    // upstream: getfloat('sense_resistor', 0.110, above=0.)
    senseResistor_ = config.getFloatOr("sense_resistor", 0.110,
                                       std::nullopt, std::nullopt, 0.)
                         .value_or(0.110);
    const auto [vsense, irun, ihold] =
        calcCurrent(runCurrent, holdCurrent);
    fields_->setField("vsense", vsense ? 1 : 0);
    fields_->setField("ihold", ihold);
    fields_->setField("irun", irun);
}

int Tmc2130CurrentHelper::calcCurrentBits(double current, bool vsense) const
{
    const double senseResistor = senseResistor_ + 0.020;
    const double vref = vsense ? 0.18 : 0.32;
    int cs = static_cast<int>(32. * senseResistor * current *
                                  std::sqrt(2.) / vref +
                              .5) -
             1;
    return std::max(0, std::min(31, cs));
}

double Tmc2130CurrentHelper::calcCurrentFromBits(int cs,
                                                 bool vsense) const
{
    const double senseResistor = senseResistor_ + 0.020;
    const double vref = vsense ? 0.18 : 0.32;
    return (cs + 1) * vref / (32. * senseResistor * std::sqrt(2.));
}

std::tuple<bool, int, int>
Tmc2130CurrentHelper::calcCurrent(double runCurrent,
                                  double holdCurrent) const
{
    bool vsense = true;
    int irun = calcCurrentBits(runCurrent, true);
    if (irun == 31) {
        const double cur = calcCurrentFromBits(irun, true);
        if (cur < runCurrent) {
            const int irun2 = calcCurrentBits(runCurrent, false);
            const double cur2 = calcCurrentFromBits(irun2, false);
            if (std::abs(runCurrent - cur2) <
                std::abs(runCurrent - cur)) {
                vsense = false;
                irun = irun2;
            }
        }
    }
    const int ihold =
        calcCurrentBits(std::min(holdCurrent, runCurrent), vsense);
    return {vsense, irun, ihold};
}

TmcCurrentInfo Tmc2130CurrentHelper::getCurrent() const
{
    const int irun = static_cast<int>(fields_->getField("irun"));
    const int ihold = static_cast<int>(fields_->getField("ihold"));
    const bool vsense = fields_->getField("vsense") != 0;
    TmcCurrentInfo info;
    info.run = calcCurrentFromBits(irun, vsense);
    info.hold = calcCurrentFromBits(ihold, vsense);
    info.reqHold = reqHoldCurrent_;
    info.maxCur = kMaxCurrent;
    return info;
}

Task<void> Tmc2130CurrentHelper::setCurrent(
    double runCurrent, std::optional<double> holdCurrent,
    std::optional<double> printTime)
{
    const double hold = holdCurrent.value_or(reqHoldCurrent_);
    reqHoldCurrent_ = hold;
    const auto [vsense, irun, ihold] = calcCurrent(runCurrent, hold);
    // Update the fields cache eagerly (before the first suspension) so a
    // synchronous get_current() right after set_current observes the new
    // values, matching upstream ordering.
    const bool vsenseChanged =
        (vsense ? 1 : 0) != static_cast<int>(fields_->getField("vsense"));
    std::optional<uint32_t> chopConfVal;
    if (vsenseChanged)
        chopConfVal = fields_->setField("vsense", vsense ? 1 : 0);
    fields_->setField("ihold", ihold);
    const uint32_t iholdVal = fields_->setField("irun", irun);
    if (chopConfVal.has_value())
        co_await mcuTmc_->setRegister("CHOPCONF", *chopConfVal,
                                      printTime);
    co_await mcuTmc_->setRegister("IHOLD_IRUN", iholdVal, printTime);
    co_return;
}

// ---------------------------------------------------------------------------
// Tmc2240CurrentHelper (upstream tmc2240.TMC2240CurrentHelper)
// ---------------------------------------------------------------------------

Tmc2240CurrentHelper::Tmc2240CurrentHelper(ConfigWrapper& config,
                                           TmcDevice& mcuTmc,
                                           TmcFieldHelper& fields)
    : mcuTmc_(&mcuTmc), fields_(&fields)
{
    rref_ = config.getFloatOr("rref", 12000., 12000., 60000.)
                .value_or(12000.);
    const double maxCur = getIfsRms(3);
    // upstream: getfloat('run_current', above=0., maxval=max_cur)
    const double runCurrent = config.getFloat(
        "run_current", std::nullopt, maxCur, 0.);
    const double holdCurrent =
        config.getFloatOr("hold_current", maxCur, std::nullopt, maxCur,
                          0.)
            .value_or(maxCur);
    reqHoldCurrent_ = holdCurrent;
    const int currentRange = calcCurrentRange(runCurrent);
    fields_->setField("current_range", currentRange);
    const auto [gscaler, irun, ihold] =
        calcCurrent(runCurrent, holdCurrent);
    fields_->setField("globalscaler", gscaler);
    fields_->setField("ihold", ihold);
    fields_->setField("irun", irun);
}

double Tmc2240CurrentHelper::getIfsRms(
    std::optional<int> currentRange) const
{
    const int cr = currentRange.value_or(
        static_cast<int>(fields_->getField("current_range")));
    static constexpr double kIfs[] = {11750., 24000., 36000., 36000.};
    const int idx = std::clamp(cr, 0, 3);
    return (kIfs[idx] / rref_) / std::sqrt(2.);
}

int Tmc2240CurrentHelper::calcCurrentRange(double current)
{
    for (int currentRange = 0; currentRange < 4; ++currentRange) {
        if (current <= getIfsRms(currentRange))
            return currentRange;
    }
    return 3;
}

int Tmc2240CurrentHelper::calcGlobalscaler(double current) const
{
    const double ifsRms = getIfsRms();
    int globalscaler =
        static_cast<int>((current * 256.) / ifsRms + .5);
    globalscaler = std::max(32, globalscaler);
    if (globalscaler >= 256)
        globalscaler = 0;
    return globalscaler;
}

int Tmc2240CurrentHelper::calcCurrentBits(double current,
                                          int globalscaler) const
{
    const double ifsRms = getIfsRms();
    if (!globalscaler)
        globalscaler = 256;
    int cs = static_cast<int>(current * 256. * 32. /
                                  (globalscaler * ifsRms) -
                              1. + .5);
    return std::max(0, std::min(31, cs));
}

std::tuple<int, int, int>
Tmc2240CurrentHelper::calcCurrent(double runCurrent,
                                  double holdCurrent) const
{
    const int gscaler = calcGlobalscaler(runCurrent);
    const int irun = calcCurrentBits(runCurrent, gscaler);
    const int ihold =
        calcCurrentBits(std::min(holdCurrent, runCurrent), gscaler);
    return {gscaler, irun, ihold};
}

double Tmc2240CurrentHelper::calcCurrentFromField(
    const std::string& fieldName) const
{
    const double ifsRms = getIfsRms();
    int globalscaler =
        static_cast<int>(fields_->getField("globalscaler"));
    if (!globalscaler)
        globalscaler = 256;
    const int bits = static_cast<int>(fields_->getField(fieldName));
    return globalscaler * (bits + 1) * ifsRms / (256. * 32.);
}

TmcCurrentInfo Tmc2240CurrentHelper::getCurrent() const
{
    TmcCurrentInfo info;
    info.run = calcCurrentFromField("irun");
    info.hold = calcCurrentFromField("ihold");
    info.reqHold = reqHoldCurrent_;
    info.maxCur = getIfsRms();
    return info;
}

Task<void> Tmc2240CurrentHelper::setCurrent(
    double runCurrent, std::optional<double> holdCurrent,
    std::optional<double> printTime)
{
    const double hold = holdCurrent.value_or(reqHoldCurrent_);
    reqHoldCurrent_ = hold;
    const auto [gscaler, irun, ihold] = calcCurrent(runCurrent, hold);
    // Update the fields cache eagerly (see Tmc2130CurrentHelper).
    const uint32_t gval = fields_->setField("globalscaler", gscaler);
    fields_->setField("ihold", ihold);
    const uint32_t val = fields_->setField("irun", irun);
    co_await mcuTmc_->setRegister("GLOBALSCALER", gval, printTime);
    co_await mcuTmc_->setRegister("IHOLD_IRUN", val, printTime);
    co_return;
}

// ---------------------------------------------------------------------------
// Tmc5160CurrentHelper (upstream tmc5160.TMC5160CurrentHelper)
// ---------------------------------------------------------------------------

Tmc5160CurrentHelper::Tmc5160CurrentHelper(ConfigWrapper& config,
                                           TmcDevice& mcuTmc,
                                           TmcFieldHelper& fields)
    : mcuTmc_(&mcuTmc), fields_(&fields)
{
    // upstream: getfloat('run_current', above=0., maxval=MAX_CURRENT)
    const double runCurrent = config.getFloat(
        "run_current", std::nullopt, kMaxCurrent, 0.);
    const double holdCurrent =
        config.getFloatOr("hold_current", kMaxCurrent, std::nullopt,
                          kMaxCurrent, 0.)
            .value_or(kMaxCurrent);
    reqHoldCurrent_ = holdCurrent;
    // upstream: getfloat('sense_resistor', 0.075, above=0.)
    senseResistor_ = config.getFloatOr("sense_resistor", 0.075,
                                       std::nullopt, std::nullopt, 0.)
                         .value_or(0.075);
    const auto [gscaler, irun, ihold] =
        calcCurrent(runCurrent, holdCurrent);
    fields_->setField("globalscaler", gscaler);
    fields_->setField("ihold", ihold);
    fields_->setField("irun", irun);
}

int Tmc5160CurrentHelper::calcGlobalscaler(double current) const
{
    int globalscaler = static_cast<int>(current * 256. * std::sqrt(2.) *
                                            senseResistor_ / kVref +
                                        .5);
    globalscaler = std::max(32, globalscaler);
    if (globalscaler >= 256)
        globalscaler = 0;
    return globalscaler;
}

int Tmc5160CurrentHelper::calcCurrentBits(double current,
                                          int globalscaler) const
{
    if (!globalscaler)
        globalscaler = 256;
    int cs = static_cast<int>(current * 256. * 32. * std::sqrt(2.) *
                                  senseResistor_ /
                                  (globalscaler * kVref) -
                              1. + .5);
    return std::max(0, std::min(31, cs));
}

std::tuple<int, int, int>
Tmc5160CurrentHelper::calcCurrent(double runCurrent,
                                  double holdCurrent) const
{
    const int gscaler = calcGlobalscaler(runCurrent);
    const int irun = calcCurrentBits(runCurrent, gscaler);
    const int ihold =
        calcCurrentBits(std::min(holdCurrent, runCurrent), gscaler);
    return {gscaler, irun, ihold};
}

double Tmc5160CurrentHelper::calcCurrentFromField(
    const std::string& fieldName) const
{
    int globalscaler =
        static_cast<int>(fields_->getField("globalscaler"));
    if (!globalscaler)
        globalscaler = 256;
    const int bits = static_cast<int>(fields_->getField(fieldName));
    return globalscaler * (bits + 1) * kVref /
           (256. * 32. * std::sqrt(2.) * senseResistor_);
}

TmcCurrentInfo Tmc5160CurrentHelper::getCurrent() const
{
    TmcCurrentInfo info;
    info.run = calcCurrentFromField("irun");
    info.hold = calcCurrentFromField("ihold");
    info.reqHold = reqHoldCurrent_;
    info.maxCur = kMaxCurrent;
    return info;
}

Task<void> Tmc5160CurrentHelper::setCurrent(
    double runCurrent, std::optional<double> holdCurrent,
    std::optional<double> printTime)
{
    const double hold = holdCurrent.value_or(reqHoldCurrent_);
    reqHoldCurrent_ = hold;
    const auto [gscaler, irun, ihold] = calcCurrent(runCurrent, hold);
    // Update the fields cache eagerly (see Tmc2130CurrentHelper).
    const uint32_t gval = fields_->setField("globalscaler", gscaler);
    fields_->setField("ihold", ihold);
    const uint32_t val = fields_->setField("irun", irun);
    co_await mcuTmc_->setRegister("GLOBALSCALER", gval, printTime);
    co_await mcuTmc_->setRegister("IHOLD_IRUN", val, printTime);
    co_return;
}

// ---------------------------------------------------------------------------
// Tmc2660CurrentHelper (upstream tmc2660.TMC2660CurrentHelper)
// ---------------------------------------------------------------------------

Tmc2660CurrentHelper::Tmc2660CurrentHelper(ConfigWrapper& config,
                                           TmcDevice& mcuTmc,
                                           TmcFieldHelper& fields)
    : printer_(config.getPrinter())
    , mcuTmc_(&mcuTmc)
    , fields_(&fields)
{
    // upstream: getfloat('run_current', minval=0.1, maxval=MAX_CURRENT)
    current_ = config.getFloat("run_current", 0.1, kMaxCurrent);
    // upstream: getfloat('sense_resistor') — required, unconstrained.
    senseResistor_ = config.getFloat("sense_resistor");
    const auto [vsense, cs] = calcCurrent(current_);
    fields_->setField("cs", cs);
    fields_->setField("vsense", vsense ? 1 : 0);

    idleCurrentPercentage_ = config.getIntOr(
        "idle_current_percent", 100, 0, 100).value_or(100);
    if (idleCurrentPercentage_ < 100) {
        // Upstream event arg is the target print time.
        auto eventPrintTime = [](const EventArgs& args) {
            if (!args.empty()) {
                if (const auto* d =
                        std::get_if<double>(&args[0].data))
                    return *d;
                if (const auto* i =
                        std::get_if<int64_t>(&args[0].data))
                    return static_cast<double>(*i);
            }
            return 0.;
        };
        printer_->registerEventHandler(
            "idle_timeout:printing",
            [this, eventPrintTime](const EventArgs& args)
                -> StatusValue {
                handlePrinting(eventPrintTime(args));
                return statusNull();
            });
        printer_->registerEventHandler(
            "idle_timeout:ready",
            [this, eventPrintTime](const EventArgs& args)
                -> StatusValue {
                handleReady(eventPrintTime(args));
                return statusNull();
            });
    }
}

int Tmc2660CurrentHelper::calcCurrentBits(double current,
                                          bool vsense) const
{
    const double vref = vsense ? 0.165 : 0.310;
    const int cs = static_cast<int>(32. * senseResistor_ * current *
                                        std::sqrt(2.) / vref +
                                    .5) -
                   1;
    return std::max(0, std::min(31, cs));
}

double Tmc2660CurrentHelper::calcCurrentFromBits(int cs,
                                                 bool vsense) const
{
    const double vref = vsense ? 0.165 : 0.310;
    return (cs + 1) * vref / (32. * senseResistor_ * std::sqrt(2.));
}

std::pair<bool, int>
Tmc2660CurrentHelper::calcCurrent(double runCurrent) const
{
    bool vsense = true;
    int irun = calcCurrentBits(runCurrent, true);
    if (irun == 31) {
        const double cur = calcCurrentFromBits(irun, true);
        if (cur < runCurrent) {
            const int irun2 = calcCurrentBits(runCurrent, false);
            const double cur2 = calcCurrentFromBits(irun2, false);
            if (std::abs(runCurrent - cur2) <
                std::abs(runCurrent - cur)) {
                vsense = false;
                irun = irun2;
            }
        }
    }
    return {vsense, irun};
}

void Tmc2660CurrentHelper::updateCurrent(double current,
                                         double printTime)
{
    pendingTasks_.push_back(updateCurrentTask(current, printTime));
}

Task<void> Tmc2660CurrentHelper::updateCurrentTask(double current,
                                                   double printTime)
{
    const auto [vsense, cs] = calcCurrent(current);
    // Update the fields cache eagerly (see Tmc2130CurrentHelper).
    const uint32_t val = fields_->setField("cs", cs);
    const bool vsenseChanged =
        (vsense ? 1 : 0) !=
        static_cast<int>(fields_->getField("vsense"));
    std::optional<uint32_t> drvconfVal;
    if (vsenseChanged)
        drvconfVal = fields_->setField("vsense", vsense ? 1 : 0);
    co_await mcuTmc_->setRegister("SGCSCONF", val, printTime);
    // Only update VSENSE if we need to
    if (drvconfVal.has_value())
        co_await mcuTmc_->setRegister("DRVCONF", *drvconfVal, printTime);
    co_return;
}

void Tmc2660CurrentHelper::handlePrinting(double printTime)
{
    // Upstream subtracts 0.100 so the update lands slightly before the
    // deadline; the event arg is a print time already.
    updateCurrent(current_, printTime - 0.100);
}

void Tmc2660CurrentHelper::handleReady(double printTime)
{
    const double current =
        current_ * static_cast<double>(idleCurrentPercentage_) / 100.;
    updateCurrent(current, printTime);
}

TmcCurrentInfo Tmc2660CurrentHelper::getCurrent() const
{
    TmcCurrentInfo info;
    info.run = current_;
    info.hold = std::nullopt;
    info.reqHold = std::nullopt;
    info.maxCur = kMaxCurrent;
    return info;
}

Task<void> Tmc2660CurrentHelper::setCurrent(
    double runCurrent, std::optional<double> /*holdCurrent*/,
    std::optional<double> printTime)
{
    current_ = runCurrent;
    co_await updateCurrentTask(runCurrent,
                               printTime.value_or(0.));
    co_return;
}

// ---------------------------------------------------------------------------
// TMCErrorCheck (upstream TMCErrorCheck)
// ---------------------------------------------------------------------------

TmcErrorCheck::TmcErrorCheck(ConfigWrapper& config, TmcDevice& mcuTmc)
    : printer_(config.getPrinter())
    , stepperName_(stepperNameFromConfig(config))
    , mcuTmc_(&mcuTmc)
    , fields_(&mcuTmc.fields())
{
    // Setup for GSTAT query
    const auto drvErrReg = fields_->lookupRegister("drv_err");
    if (drvErrReg.has_value()) {
        gstatRegInfo_ = RegInfo{0, *drvErrReg, 0xffffffffu, 0xffffffffu,
                                0};
    }
    // Setup for DRV_STATUS query
    std::string regName = "DRV_STATUS";
    uint32_t mask = 0, errMask = 0, csActualMask = 0;
    const std::string& fullName = config.getName();
    const auto sp = fullName.find(' ');
    const std::string driverName =
        sp == std::string::npos ? fullName : fullName.substr(0, sp);
    if (driverName == "tmc2130") {
        // TMC2130 driver quirks
        clearGstat_ = false;
        const auto& af = fields_->allFields().at("DRV_STATUS");
        const auto it = af.find("cs_actual");
        if (it != af.end())
            csActualMask = it->second;
    } else if (driverName == "tmc2660") {
        // TMC2660 driver quirks
        irunField_ = "cs";
        regName = "READRSP@RDSEL2";
        const auto afIt = fields_->allFields().find(regName);
        if (afIt != fields_->allFields().end()) {
            const auto it = afIt->second.find("se");
            if (it != afIt->second.end())
                csActualMask = it->second;
        }
    }
    static const char* kErrFields[] = {"ot",  "s2ga", "s2gb",
                                       "s2vsa", "s2vsb"};
    static const char* kWarnFields[] = {"otpw", "t120", "t143",
                                        "t150", "t157"};
    const auto afIt = fields_->allFields().find(regName);
    if (afIt != fields_->allFields().end()) {
        const auto& regFields = afIt->second;
        for (const char* f : kErrFields) {
            const auto it = regFields.find(f);
            if (it != regFields.end()) {
                mask |= it->second;
                errMask |= it->second;
            }
        }
        for (const char* f : kWarnFields) {
            const auto it = regFields.find(f);
            if (it != regFields.end())
                mask |= it->second;
        }
    }
    drvStatusRegInfo_ = RegInfo{0, regName, mask, errMask, csActualMask};
    // Setup for temperature query
    adcTempReg_ = fields_->lookupRegister("adc_temp");
    if (adcTempReg_.has_value()) {
        auto pheaters = printer_->loadObject(config, "heaters");
        if (auto* ph = dynamic_cast<PrinterHeaters*>(pheaters.get()))
            ph->registerMonitor(config);
    }
}

Task<int64_t> TmcErrorCheck::queryRegister(RegInfo& info, bool tryClear)
{
    int64_t clearedFlags = 0;
    int count = 0;
    while (true) {
        uint32_t val = 0;
        bool uartReadRetry = false;
        try {
            val = co_await mcuTmc_->getRegister(info.regName);
        } catch (const CommandError& e) {
            ++count;
            if (count < 3 &&
                std::string(e.what())
                        .rfind("Unable to read tmc uart", 0) == 0) {
                // Allow more retries on a TMC UART read error
                uartReadRetry = true;
            } else {
                throw;
            }
        }
        if (uartReadRetry) {
            co_await reactorSleep(printer_->reactor(), 0.050);
            continue;
        }
        if ((val & info.mask) !=
            (static_cast<uint32_t>(info.lastValue) & info.mask)) {
            const std::string fmt =
                fields_->prettyFormat(info.regName, val);
            printer_->log("TMC '" + stepperName_ + "' reports " + fmt);
        }
        info.lastValue = val;
        if (!(val & info.errMask)) {
            if (!info.csActualMask || (val & info.csActualMask))
                break;
            const int64_t irun = fields_->getField(irunField_);
            if (!checkTimerActive_ || irun < 4)
                break;
            if (irunField_ == "irun" && !fields_->getField("ihold"))
                break;
            // CS_ACTUAL field of zero - indicates a driver reset
        }
        ++count;
        if (count >= 3) {
            const std::string fmt =
                fields_->prettyFormat(info.regName, val);
            throw CommandError("TMC '" + stepperName_ +
                               "' reports error: " + fmt);
        }
        if (tryClear && (val & info.errMask)) {
            tryClear = false;
            clearedFlags |= val & info.errMask;
            co_await mcuTmc_->setRegister(info.regName,
                                          val & info.errMask,
                                          std::nullopt);
        }
    }
    co_return clearedFlags;
}

Task<void> TmcErrorCheck::queryTemperature()
{
    try {
        const uint32_t v = co_await mcuTmc_->getRegister(*adcTempReg_);
        adcTemp_ = v;
    } catch (const CommandError&) {
        // Ignore comms error for temperature
        adcTemp_ = std::nullopt;
    }
    co_return;
}

Task<void> TmcErrorCheck::runPeriodic(double eventtime)
{
    try {
        co_await doPeriodicCheck(eventtime);
    } catch (const std::exception& e) {
        printer_->invokeShutdown(e.what());
    }
    checkRunning_ = false;
    co_return;
}

Task<void> TmcErrorCheck::doPeriodicCheck(double eventtime)
{
    try {
        co_await queryRegister(drvStatusRegInfo_);
        if (gstatRegInfo_.has_value())
            co_await queryRegister(*gstatRegInfo_);
        if (adcTempReg_.has_value())
            co_await queryTemperature();
    } catch (const CommandError& e) {
        printer_->invokeShutdown(e.what());
        co_return;
    }
    (void)eventtime;
    co_return;
}

double TmcErrorCheck::checkEvent(double eventtime)
{
    if (!checkRunning_) {
        checkRunning_ = true;
        pendingTasks_.push_back(runPeriodic(eventtime));
    }
    return eventtime + 1.;
}

void TmcErrorCheck::stopChecks()
{
    if (!checkTimerActive_)
        return;
    printer_->reactor().unregisterTimer(checkTimer_);
    checkTimer_ = TimerHandle{};
    checkTimerActive_ = false;
}

Task<bool> TmcErrorCheck::startChecks()
{
    if (checkTimerActive_)
        stopChecks();
    int64_t clearedFlags = co_await queryRegister(drvStatusRegInfo_);
    if (gstatRegInfo_.has_value())
        clearedFlags = co_await queryRegister(*gstatRegInfo_, clearGstat_);
    const double curtime = printer_->reactor().monotonic();
    checkTimer_ = printer_->reactor().registerTimer(
        [this](double et) { return checkEvent(et); }, curtime + 1.);
    checkTimerActive_ = true;
    bool didReset = false;
    if (clearedFlags) {
        const auto gstatIt = fields_->allFields().find("GSTAT");
        if (gstatIt != fields_->allFields().end()) {
            const auto resetIt = gstatIt->second.find("reset");
            if (resetIt != gstatIt->second.end() &&
                (clearedFlags & resetIt->second))
                didReset = true;
        }
    }
    co_return didReset;
}

StatusMap TmcErrorCheck::getStatus(double /*eventtime*/)
{
    StatusMap out;
    if (!checkTimerActive_) {
        out.items["drv_status"] = statusNull();
        out.items["temperature"] = statusNull();
        return out;
    }
    std::optional<double> temp;
    if (adcTemp_.has_value())
        temp = std::round((*adcTemp_ - 2038) / 7.7 * 100.) / 100.;
    const int64_t lastValue = drvStatusRegInfo_.lastValue;
    if (!lastDrvStatus_.has_value() || *lastDrvStatus_ != lastValue) {
        lastDrvStatus_ = lastValue;
        const auto fields = fields_->getRegFields(drvStatusRegInfo_.regName,
                                                  static_cast<uint32_t>(
                                                      lastValue));
        StatusMap drv;
        for (const auto& [n, v] : fields)
            if (v)
                drv.items[n] = statusInt(v);
        lastDrvFields_ = std::move(drv);
        lastDrvFieldsValid_ = true;
    }
    if (lastDrvFieldsValid_)
        out.items["drv_status"] =
            statusObject(cloneStatusMap(lastDrvFields_));
    else
        out.items["drv_status"] = statusNull();
    out.items["temperature"] =
        temp.has_value() ? statusDouble(*temp) : statusNull();
    return out;
}

// ---------------------------------------------------------------------------
// TMCStallguardDump (upstream TMCStallguardDump)
// ---------------------------------------------------------------------------

TmcStallguardDump::TmcStallguardDump(ConfigWrapper& config,
                                     TmcDevice& mcuTmc)
    : printer_(config.getPrinter())
    , stepperName_(stepperNameFromConfig(config))
    , mcuTmc_(&mcuTmc)
    , mcu_(mcuTmc.getMcu())
    , fields_(&mcuTmc.fields())
{
    // It is possible to support TMC2660, just disable it for now
    const auto drvStatusIt = fields_->allFields().find("DRV_STATUS");
    if (drvStatusIt == fields_->allFields().end())
        return;
    // Collect driver capabilities
    const auto sgIt = drvStatusIt->second.find("sg_result");
    if (sgIt != drvStatusIt->second.end() && sgIt->second)
        sg2Supp_ = true;
    // New drivers have separate register for SG4 result
    if (mcuTmc_->nameToReg().count("SG_RESULT"))
        sg4RegName_ = "SG_RESULT";
    // 2240 supports both SG2 & SG4
    if (!sg4RegName_.has_value() &&
        mcuTmc_->nameToReg().count("SG4_RESULT"))
        sg4RegName_ = "SG4_RESULT";
    // TMC2208: upstream's `sg2_supp is None` check is dead code
    // (sg2_supp is a bool); the helper stays active with sg_result=-1
    // samples, matching upstream behavior.
    active_ = true;
    // Bulk API
    batchBulk_ = std::make_unique<BatchBulkHelper>(
        *printer_,
        [this](double et) { return dumpTask(et); },
        [this]() { return start(); },
        [this]() { return stop(); });
    // Upstream: add_mux_endpoint("tmc/stallguard_dump", "name",
    // self.stepper_name, {'header': ('time','sg_result','cs_actual')}).
    StatusList header;
    header.items.push_back(statusString("time"));
    header.items.push_back(statusString("sg_result"));
    header.items.push_back(statusString("cs_actual"));
    StatusMap apiResp;
    apiResp.items["header"] = statusArray(std::move(header));
    batchBulk_->addMuxEndpoint("tmc/stallguard_dump", "name",
                               stepperName_, std::move(apiResp));
}

Task<void> TmcStallguardDump::start()
{
    error_ = std::nullopt;
    const TmcRegRaw status = co_await mcuTmc_->getRegisterRaw("DRV_STATUS");
    if (status.spiStatus)
        optimizedSpi_ = true;
    Reactor& reactor = printer_->reactor();
    queryTimer_ = reactor.registerTimer(
        [this](double et) { return queryEvent(et); }, reactor.NOW);
    queryTimerActive_ = true;
    queryDone_ = false;
    co_return;
}

Task<void> TmcStallguardDump::stop()
{
    if (queryTimerActive_) {
        printer_->reactor().unregisterTimer(queryTimer_);
        queryTimer_ = TimerHandle{};
        queryTimerActive_ = false;
    }
    samples_.clear();
    co_return;
}

double TmcStallguardDump::queryEvent(double eventtime)
{
    if (!queryRunning_) {
        queryRunning_ = true;
        pendingTasks_.push_back(runQuery(eventtime));
    }
    // optimized_spi: TMC2130/TMC5160/TMC2240 query as fast as possible;
    // UART is throttled to 200Hz upstream.
    return eventtime + (optimizedSpi_ ? 0.001 : 0.005);
}

Task<void> TmcStallguardDump::runQuery(double eventtime)
{
    try {
        co_await queryTmc(eventtime);
    } catch (const std::exception& e) {
        error_ = e.what();
        // Upstream returns reactor.NEVER on error — stop the timer.
        if (queryTimerActive_) {
            printer_->reactor().unregisterTimer(queryTimer_);
            queryTimer_ = TimerHandle{};
            queryTimerActive_ = false;
        }
    }
    queryRunning_ = false;
    co_return;
}

Task<void> TmcStallguardDump::queryTmc(double eventtime)
{
    int64_t sgResult = -1;
    int64_t csActual = -1;
    double recvTime = eventtime;
    if (optimizedSpi_ || sg4RegName_ == "SG4_RESULT") {
        // TMC2130/TMC5160/TMC2240
        const TmcRegRaw status =
            co_await mcuTmc_->getRegisterRaw("DRV_STATUS");
        const uint32_t regVal = status.data.value_or(0);
        csActual = fields_->getField("cs_actual", regVal);
        sgResult = fields_->getField("sg_result", regVal);
        const int64_t isStealth = fields_->getField("stealth", regVal);
        recvTime = status.receiveTime;
        if (isStealth && sg4RegName_ == "SG4_RESULT") {
            const TmcRegRaw sg4 =
                co_await mcuTmc_->getRegisterRaw("SG4_RESULT");
            sgResult = sg4.data.value_or(0);
            recvTime = sg4.receiveTime;
        }
    } else {
        // TMC2209
        if (sg4RegName_ == "SG_RESULT") {
            const TmcRegRaw sg4 =
                co_await mcuTmc_->getRegisterRaw("SG_RESULT");
            sgResult = sg4.data.value_or(0);
            recvTime = sg4.receiveTime;
        }
    }
    const double printTime = mcu_->estimatedPrintTime(recvTime);
    samples_.push_back(
        {printTime, static_cast<double>(sgResult),
         static_cast<double>(csActual)});
    co_return;
}

Task<StatusMap> TmcStallguardDump::dumpTask(double /*eventtime*/)
{
    if (error_.has_value())
        throw CommandError(*error_);
    std::vector<std::array<double, 3>> samples;
    samples.swap(samples_);
    StatusList list;
    list.items.reserve(samples.size());
    for (const auto& s : samples) {
        StatusList entry;
        entry.items.push_back(statusDouble(s[0]));
        entry.items.push_back(statusDouble(s[1]));
        entry.items.push_back(statusDouble(s[2]));
        list.items.push_back(statusArray(std::move(entry)));
    }
    StatusMap out;
    out.items["data"] = statusArray(std::move(list));
    co_return out;
}

// ---------------------------------------------------------------------------
// TMCVirtualPinHelper (upstream TMCVirtualPinHelper)
// ---------------------------------------------------------------------------

TmcVirtualPinHelper::TmcVirtualPinHelper(ConfigWrapper& config,
                                         TmcDevice& mcuTmc)
    : printer_(config.getPrinter())
    , mcuTmc_(&mcuTmc)
    , fields_(&mcuTmc.fields())
{
    if (fields_->lookupRegister("diag0_stall").has_value()) {
        const auto diag0 = config.getOr("diag0_pin", std::nullopt);
        if (diag0.has_value()) {
            diagPin_ = *diag0;
            diagPinField_ = "diag0_stall";
        } else {
            diagPin_ = config.getOr("diag1_pin", std::nullopt);
            diagPinField_ = "diag1_stall";
        }
    } else {
        diagPin_ = config.getOr("diag_pin", std::nullopt);
        diagPinField_ = std::nullopt;
    }
    // Register virtual_endstop pin
    const std::string& full = config.getName();
    const auto sp = full.find(' ');
    const std::string first =
        sp == std::string::npos ? full : full.substr(0, sp);
    const auto lp = full.find_last_of(' ');
    const std::string last =
        lp == std::string::npos ? full : full.substr(lp + 1);
    auto pinsObj = printer_->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (ppins)
        ppins->registerChip(first + "_" + last, this);
}

std::shared_ptr<PrinterObject> TmcVirtualPinHelper::setupPin(
    const std::string& pinType, const PinParams& params)
{
    auto pinsObj = printer_->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!ppins)
        throw PinError("pins object not available");
    if (pinType != "endstop" || params.pin != "virtual_endstop")
        throw PinError("tmc virtual endstop only useful as endstop");
    if (params.invert || params.pullup)
        throw PinError("Can not pullup/invert tmc virtual pin");
    if (!diagPin_.has_value())
        throw PinError("tmc virtual endstop requires diag pin config");
    // Setup for sensorless homing
    printer_->registerEventHandler(
        "homing:homing_move_begin",
        [this](const EventArgs&) -> StatusValue {
            handleHomingMoveBegin();
            return statusNull();
        });
    printer_->registerEventHandler(
        "homing:homing_move_end",
        [this](const EventArgs&) -> StatusValue {
            handleHomingMoveEnd();
            return statusNull();
        });
    mcuEndstop_ = ppins->setupPin("endstop", *diagPin_);
    mcuEndstopIEndstop_ = dynamic_cast<IEndstop*>(mcuEndstop_.get());
    return mcuEndstop_;
}

void TmcVirtualPinHelper::setField(const std::string& fieldName,
                                   int64_t value)
{
    prevState_[fieldName] = fields_->getField(fieldName);
    const auto regName = fields_->lookupRegister(fieldName);
    if (regName.has_value())
        dirtyRegs_[*regName] = fields_->setField(fieldName, value);
}

Task<void> TmcVirtualPinHelper::sendFields()
{
    for (const auto& [reg, val] : dirtyRegs_)
        co_await mcuTmc_->setRegister(reg, val, std::nullopt);
    dirtyRegs_.clear();
    co_return;
}

void TmcVirtualPinHelper::scheduleSend()
{
    if (dirtyRegs_.empty())
        return;
    pendingTasks_.push_back(sendFields());
}

void TmcVirtualPinHelper::handleHomingMoveBegin()
{
    auto* hmove =
        static_cast<HomingMove*>(printer_->activeHomingMove());
    if (!hmove || !mcuEndstopIEndstop_)
        return;
    const auto endstops = hmove->getEndstops();
    if (std::find(endstops.begin(), endstops.end(),
                  mcuEndstopIEndstop_) == endstops.end())
        return;
    int64_t sg4Thrs = 0;
    if (fields_->lookupRegister("sg4_thrs").has_value())
        sg4Thrs = fields_->getField("sg4_thrs");
    // Enable/disable stealthchop
    const auto reg = fields_->lookupRegister("en_pwm_mode");
    if (!reg.has_value()) {
        // On "stallguard4" drivers, "stealthchop" must be enabled
        setField("tpwmthrs", 0);
        setField("en_spreadcycle", 0);
    } else if (sg4Thrs) {
        // TMC2240 using SG4, "stealthchop" must be enabled
        setField("en_pwm_mode", 1);
        setField("tpwmthrs", 0);
        if (diagPinField_.has_value())
            setField(*diagPinField_, 1);
    } else {
        // On earlier drivers, "stealthchop" must be disabled
        setField("en_pwm_mode", 0);
        if (diagPinField_.has_value())
            setField(*diagPinField_, 1);
    }
    // Enable tcoolthrs (if not already)
    if (fields_->getField("tcoolthrs") == 0)
        setField("tcoolthrs", 0xfffff);
    // Disable thigh
    if (fields_->lookupRegister("thigh").has_value())
        setField("thigh", 0);
    scheduleSend();
}

void TmcVirtualPinHelper::handleHomingMoveEnd()
{
    auto* hmove =
        static_cast<HomingMove*>(printer_->activeHomingMove());
    if (!hmove || !mcuEndstopIEndstop_)
        return;
    const auto endstops = hmove->getEndstops();
    if (std::find(endstops.begin(), endstops.end(),
                  mcuEndstopIEndstop_) == endstops.end())
        return;
    // Restore previous state
    const auto prev = prevState_;
    for (const auto& [field, val] : prev)
        setField(field, val);
    scheduleSend();
    prevState_.clear();
}

// ---------------------------------------------------------------------------
// TMCCommandHelper (upstream TMCCommandHelper)
// ---------------------------------------------------------------------------

TmcCommandHelper::TmcCommandHelper(ConfigWrapper& config,
                                   TmcDevice& mcuTmc,
                                   TmcCurrentHelper& currentHelper)
    : printer_(config.getPrinter())
    , config_(&config)
    , stepperName_(stepperNameFromConfig(config))
    , name_(lastNameWord(config))
    , mcuTmc_(&mcuTmc)
    , currentHelper_(&currentHelper)
    , fields_(&mcuTmc.fields())
    , enableMutex_(printer_->reactor().mutex())
{
    // Stepper enable/disable tracking
    // Upstream: printer.load_object(config, 'stepper_enable', None)
    auto seObj = printer_->loadObject(
        config, "stepper_enable", std::shared_ptr<PrinterObject>{});
    stepperEnableObj_ = seObj;
    stepperEnable_ = dynamic_cast<PrinterStepperEnable*>(seObj.get());
    // Common tmc helpers
    echeckHelper_ =
        std::make_unique<TmcErrorCheck>(config, mcuTmc);
    recordHelper_ =
        std::make_unique<TmcStallguardDump>(config, mcuTmc);
    tmcMicrostepHelper(config, mcuTmc);
    // Register callbacks
    printer_->registerEventHandler(
        "stepper:sync_mcu_position",
        [this](const EventArgs& args) -> StatusValue {
            handleSyncMcuPosEvent(args);
            return statusNull();
        });
    printer_->registerEventHandler(
        "stepper:set_dir_inverted",
        [this](const EventArgs& args) -> StatusValue {
            handleSyncMcuPosEvent(args);
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:mcu_identify",
        [this](const EventArgs&) -> StatusValue {
            handleMcuIdentify();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    // Register commands
    gcode_ = lookupGcode(*printer_);
    if (gcode_) {
        gcode_->registerMuxCommand(
            "SET_TMC_FIELD", "STEPPER", name_,
            [this](GcodeCommand& g) { cmdSetTmcField(g); },
            "Set a register field of a TMC driver");
        gcode_->registerMuxCommand(
            "INIT_TMC", "STEPPER", name_,
            [this](GcodeCommand& g) { cmdInitTmc(g); },
            "Initialize TMC stepper driver registers");
        gcode_->registerMuxCommand(
            "SET_TMC_CURRENT", "STEPPER", name_,
            [this](GcodeCommand& g) { cmdSetTmcCurrent(g); },
            "Set the current of a TMC driver");
    }
}

void TmcCommandHelper::setupRegisterDump(
    std::vector<std::string> readRegisters, TmcReadTranslate readTranslate)
{
    readRegisters_ = std::move(readRegisters);
    readTranslate_ = std::move(readTranslate);
    if (gcode_ && !dumpRegistered_) {
        dumpRegistered_ = true;
        gcode_->registerMuxCommand(
            "DUMP_TMC", "STEPPER", name_,
            [this](GcodeCommand& g) { cmdDumpTmc(g); },
            "Read and display TMC stepper driver registers");
    }
}

// -- G-code commands ---------------------------------------------------------

void TmcCommandHelper::cmdInitTmc(GcodeCommand& gcmd)
{
    (void)gcmd;
    printer_->log("INIT_TMC " + name_);
    ToolHead* toolhead = lookupToolHead(*printer_);
    const double printTime =
        toolhead ? toolhead->getLastMoveTime() : 0.;
    pendingTasks_.push_back(guardedInit(printTime));
}

Task<void> TmcCommandHelper::guardedInit(double printTime)
{
    try {
        co_await initRegisters(printTime);
    } catch (const CommandError& e) {
        printer_->invokeShutdown(e.what());
    } catch (const std::exception& e) {
        printer_->invokeShutdown(e.what());
    }
    co_return;
}

void TmcCommandHelper::cmdSetTmcField(GcodeCommand& gcmd)
{
    std::string fieldName = gcmd.get("FIELD");
    for (char& c : fieldName)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    const auto regName = fields_->lookupRegister(fieldName);
    if (!regName.has_value())
        throw CommandError("Unknown field name '" + fieldName + "'");
    const bool hasValue = hasParam(gcmd, "VALUE");
    const bool hasVelocity = hasParam(gcmd, "VELOCITY");
    if (hasValue == hasVelocity)
        throw CommandError("Specify either VALUE or VELOCITY");
    int64_t value = 0;
    if (hasVelocity) {
        if (!mcuTmc_->tmcFrequency().has_value())
            throw CommandError(
                "VELOCITY parameter not supported by this driver");
        // upstream: gcmd.get_float('VELOCITY', None, minval=0.)
        const double velocity = gcmd.getFloat("VELOCITY", 0., 0.);
        value = tmcTstepHelper(*mcuTmc_, velocity, stepper_, *config_);
    } else {
        value = gcmd.getInt("VALUE");
    }
    const uint32_t regVal = fields_->setField(fieldName, value);
    ToolHead* toolhead = lookupToolHead(*printer_);
    const double printTime =
        toolhead ? toolhead->getLastMoveTime() : 0.;
    pendingTasks_.push_back(
        guardedSetRegister(*regName, regVal, printTime));
}

Task<void> TmcCommandHelper::guardedSetRegister(
    std::string regName, uint32_t val, double printTime)
{
    try {
        co_await mcuTmc_->setRegister(regName, val, printTime);
    } catch (const CommandError& e) {
        reportAsyncCommandError(*printer_, *gcode_, e.what());
    } catch (const std::exception& e) {
        printer_->invokeShutdown(e.what());
    }
    co_return;
}

void TmcCommandHelper::cmdSetTmcCurrent(GcodeCommand& gcmd)
{
    auto cur = currentHelper_->getCurrent();
    std::optional<double> runCurrent, holdCurrent;
    if (hasParam(gcmd, "CURRENT"))
        // upstream: minval=0., maxval=max_cur
        runCurrent = gcmd.getFloat("CURRENT", 0., 0., cur.maxCur);
    if (hasParam(gcmd, "HOLDCURRENT"))
        holdCurrent = gcmd.getFloat("HOLDCURRENT", 0., std::nullopt,
                                    cur.maxCur, 0.);
    if (runCurrent.has_value() || holdCurrent.has_value()) {
        if (!runCurrent.has_value())
            runCurrent = cur.run;
        if (!holdCurrent.has_value())
            holdCurrent = cur.reqHold;
        ToolHead* toolhead = lookupToolHead(*printer_);
        const double printTime =
            toolhead ? toolhead->getLastMoveTime() : 0.;
        pendingTasks_.push_back(
            guardedSetCurrent(*runCurrent, holdCurrent, printTime));
        // Report values (fields cache is updated eagerly by the coroutine
        // before its first suspension, matching upstream ordering).
        cur = currentHelper_->getCurrent();
    }
    // Report values
    if (!cur.hold.has_value()) {
        gcmd.responder()->respondInfo(
            std::format("Run Current: {:.2f}A", cur.run));
    } else {
        gcmd.responder()->respondInfo(std::format(
            "Run Current: {:.2f}A Hold Current: {:.2f}A", cur.run,
            *cur.hold));
    }
}

Task<void> TmcCommandHelper::guardedSetCurrent(
    double runCurrent, std::optional<double> holdCurrent,
    double printTime)
{
    try {
        co_await currentHelper_->setCurrent(runCurrent, holdCurrent,
                                            printTime);
    } catch (const CommandError& e) {
        reportAsyncCommandError(*printer_, *gcode_, e.what());
    } catch (const std::exception& e) {
        printer_->invokeShutdown(e.what());
    }
    co_return;
}

void TmcCommandHelper::cmdDumpTmc(GcodeCommand& gcmd)
{
    if (!gcode_)
        throw CommandError("gcode object not available");
    auto durable = durableGcmd(*gcode_, gcmd);
    pendingTasks_.push_back(
        runGuardedDump(runDumpTmc(durable), *printer_, *gcode_));
}

Task<void> TmcCommandHelper::runDumpTmc(
    std::shared_ptr<GcodeCommand> gcmd)
{
    const auto& registers = fields_->registers();
    // Upstream fields.registers is an OrderedDict name->val.
    auto findRegister = [&](const std::string& regName)
        -> std::optional<uint32_t> {
        for (const auto& [n, v] : registers)
            if (n == regName)
                return v;
        return std::nullopt;
    };
    const auto regParam = gcmd->params().find("REGISTER");
    if (regParam != nullptr) {
        std::string regName = *regParam;
        for (char& c : regName)
            c = static_cast<char>(std::toupper(
                static_cast<unsigned char>(c)));
        const auto val = findRegister(regName);
        const bool inRead =
            std::find(readRegisters_.begin(), readRegisters_.end(),
                      regName) != readRegisters_.end();
        if (val.has_value() && !inRead) {
            // write-only register
            gcmd->responder()->respondInfo(
                fields_->prettyFormat(regName, *val));
        } else if (inRead) {
            // readable register
            uint32_t rval = co_await mcuTmc_->getRegister(regName);
            if (readTranslate_) {
                auto translated = readTranslate_(regName, rval);
                regName = std::move(translated.first);
                rval = translated.second;
            }
            gcmd->responder()->respondInfo(
                fields_->prettyFormat(regName, rval));
        } else {
            throw CommandError("Unknown register name '" + regName +
                               "'");
        }
    } else {
        gcmd->responder()->respondInfo(
            "========== Write-only registers ==========");
        for (const auto& [regName, val] : registers) {
            if (std::find(readRegisters_.begin(), readRegisters_.end(),
                          regName) == readRegisters_.end())
                gcmd->responder()->respondInfo(
                    fields_->prettyFormat(regName, val));
        }
        gcmd->responder()->respondInfo(
            "========== Queried registers ==========");
        for (const auto& regName : readRegisters_) {
            uint32_t rval = co_await mcuTmc_->getRegister(regName);
            std::string outName = regName;
            if (readTranslate_) {
                auto translated = readTranslate_(outName, rval);
                outName = std::move(translated.first);
                rval = translated.second;
            }
            gcmd->responder()->respondInfo(
                fields_->prettyFormat(outName, rval));
        }
    }
    co_return;
}

// -- Stepper phase tracking ---------------------------------------------------

int TmcCommandHelper::getPhases() const
{
    return (256 >> fields_->getField("mres")) * 4;
}

std::pair<std::optional<int64_t>, int>
TmcCommandHelper::getPhaseOffset() const
{
    return {mcuPhaseOffset_, getPhases()};
}

Task<int64_t> TmcCommandHelper::queryPhase()
{
    std::string fieldName = "mscnt";
    if (!fields_->lookupRegister(fieldName).has_value()) {
        // TMC2660 uses MSTEP
        fieldName = "mstep";
    }
    const auto regName = fields_->lookupRegister(fieldName);
    const uint32_t reg = co_await mcuTmc_->getRegister(*regName);
    co_return fields_->getField(fieldName, reg);
}

Task<void> TmcCommandHelper::syncMcuPos(MCUStepper& stepper)
{
    int64_t driverPhase = 0;
    try {
        driverPhase = co_await queryPhase();
    } catch (const CommandError& e) {
        printer_->log("Unable to obtain tmc " + stepperName_ + " phase");
        mcuPhaseOffset_ = std::nullopt;
        if (stepperEnable_ &&
            stepperEnable_->lookupEnable(stepperName_).isMotorEnabled())
            throw;
        co_return;
    }
    if (!stepper.getDirInverted().first)
        driverPhase = 1023 - driverPhase;
    const int phases = getPhases();
    // Python int() truncates toward zero; the value is non-negative here.
    int64_t phase = static_cast<int64_t>(
                        std::floor(static_cast<double>(driverPhase) /
                                       1024. * phases +
                                   .5)) %
                    phases;
    const int64_t mcuPos = stepper.getMcuPosition();
    // Python % is always non-negative; C++ % can go negative.
    int64_t moff = (phase - mcuPos) % phases;
    if (moff < 0)
        moff += phases;
    if (mcuPhaseOffset_.has_value() && *mcuPhaseOffset_ != moff)
        printer_->log(std::format(
            "Stepper {} phase change (was {} now {})", stepperName_,
            *mcuPhaseOffset_, moff));
    // upstream logs a warning; keep it as a log line
    mcuPhaseOffset_ = moff;
    co_return;
}

void TmcCommandHelper::handleSyncMcuPosEvent(const EventArgs& args)
{
    const auto stepperName = eventArgString(args, 0);
    if (!stepperName.has_value() || *stepperName != stepperName_)
        return;
    if (!stepper_)
        return;
    pendingTasks_.push_back(guardedSyncPos());
}

Task<void> TmcCommandHelper::guardedSyncPos()
{
    try {
        co_await syncMcuPos(*stepper_);
    } catch (const CommandError& e) {
        printer_->invokeShutdown(e.what());
    } catch (const std::exception& e) {
        printer_->invokeShutdown(e.what());
    }
    co_return;
}

// -- Stepper enable/disable ----------------------------------------------------

Task<void> TmcCommandHelper::doEnable(double printTime)
{
    if (toff_.has_value())
        // Shared enable via comms handling
        fields_->setField("toff", *toff_);
    co_await initRegisters(std::nullopt);
    const bool didReset = co_await echeckHelper_->startChecks();
    if (didReset)
        mcuPhaseOffset_ = std::nullopt;
    // Calculate phase offset
    if (mcuPhaseOffset_.has_value())
        co_return;
    if (gcode_) {
        auto guard = co_await gcode_->getMutex().lock();
        if (mcuPhaseOffset_.has_value())
            co_return;
        printer_->log("Pausing toolhead to calculate " + stepperName_ +
                      " phase offset");
        ToolHead* toolhead = lookupToolHead(*printer_);
        if (toolhead)
            co_await toolhead->waitMovesTask();
        co_await syncMcuPos(*stepper_);
    }
    (void)printTime;
    co_return;
}

Task<void> TmcCommandHelper::doDisable(double printTime)
{
    if (toff_.has_value()) {
        const uint32_t val = fields_->setField("toff", 0);
        const auto regName = fields_->lookupRegister("toff");
        if (regName.has_value())
            co_await mcuTmc_->setRegister(*regName, val, printTime);
    }
    echeckHelper_->stopChecks();
    co_return;
}

Task<void> TmcCommandHelper::enableTask(double printTime, bool isEnable)
{
    try {
        auto guard = co_await enableMutex_.lock();
        if (isEnable)
            co_await doEnable(printTime);
        else
            co_await doDisable(printTime);
    } catch (const CommandError& e) {
        printer_->invokeShutdown(e.what());
    } catch (const std::exception& e) {
        printer_->invokeShutdown(e.what());
    }
    co_return;
}

void TmcCommandHelper::handleStepperEnable(double printTime,
                                           bool isEnable)
{
    if (!printer_)
        return;
    printer_->reactor().registerCallback(
        [this, printTime, isEnable](double /*eventtime*/) {
            pendingTasks_.push_back(enableTask(printTime, isEnable));
        });
}

Task<void> TmcCommandHelper::initRegisters(
    std::optional<double> printTime)
{
    // Send registers.  Upstream iterates list(registers.keys()) and
    // re-reads each value inside the loop (`val` may change during the
    // loop), so snapshot the names first.
    std::vector<std::string> regNames;
    regNames.reserve(fields_->registers().size());
    for (const auto& [n, v] : fields_->registers())
        regNames.push_back(n);
    for (const auto& regName : regNames) {
        uint32_t val = 0;
        for (const auto& [n, v] : fields_->registers())
            if (n == regName) {
                val = v;
                break;
            }
        co_await mcuTmc_->setRegister(regName, val, printTime);
    }
    co_return;
}

// -- Event handlers --------------------------------------------------------------

void TmcCommandHelper::handleMcuIdentify()
{
    // Lookup stepper object
    ForceMove* forceMove = lookupForceMove(*printer_);
    if (!forceMove)
        throw CommandError("force_move object not available");
    stepper_ = forceMove->lookupStepper(stepperName_);
    // Note pulse duration and step_both_edge optimizations available
    stepper_->setupDefaultPulseDuration(.000000100, true);
}

void TmcCommandHelper::handleConnect()
{
    if (!stepper_)
        return;
    // Check if using step on both edges optimization
    const auto [pulseDuration, stepBothEdge] =
        stepper_->getPulseDuration();
    (void)pulseDuration;
    if (stepBothEdge)
        fields_->setField("dedge", 1);
    // Check for soft stepper enable/disable
    if (!stepperEnable_)
        return;
    EnableTracking& enableLine =
        stepperEnable_->lookupEnable(stepperName_);
    enableLine.registerStateCallback(
        [this](double printTime, bool isEnable) {
            handleStepperEnable(printTime, isEnable);
        });
    if (!enableLine.hasDedicatedEnable()) {
        toff_ = fields_->getField("toff");
        fields_->setField("toff", 0);
        printer_->log("Enabling TMC virtual enable for '" + stepperName_ +
                      "'");
    }
    // Send init
    pendingTasks_.push_back(guardedConnectInit());
}

Task<void> TmcCommandHelper::guardedConnectInit()
{
    try {
        co_await initRegisters(std::nullopt);
    } catch (const CommandError& e) {
        printer_->log("TMC " + name_ + " failed to init: " +
                      std::string(e.what()));
        co_return;
    } catch (const std::exception& e) {
        printer_->log("TMC " + name_ + " failed to init: " +
                      std::string(e.what()));
        co_return;
    }
    co_return;
}

// -- get_status -------------------------------------------------------------------

StatusMap TmcCommandHelper::getStatus(double eventtime)
{
    StatusMap res;
    std::optional<double> cpos;
    if (stepper_ && mcuPhaseOffset_.has_value())
        cpos = stepper_->mcuToCommandedPosition(*mcuPhaseOffset_);
    const auto current = currentHelper_->getCurrent();
    res.items["mcu_phase_offset"] =
        mcuPhaseOffset_.has_value()
            ? statusInt(*mcuPhaseOffset_)
            : statusNull();
    res.items["phase_offset_position"] =
        cpos.has_value() ? statusDouble(*cpos) : statusNull();
    res.items["run_current"] = statusDouble(current.run);
    res.items["hold_current"] =
        current.hold.has_value() ? statusDouble(*current.hold)
                                 : statusNull();
    const StatusMap es = echeckHelper_->getStatus(eventtime);
    for (const auto& [k, v] : es.items)
        res.items[k] = cloneStatusValue(v);
    return res;
}

// ---------------------------------------------------------------------------
// Config helpers (upstream tmc.py bottom section)
// ---------------------------------------------------------------------------

void tmcWaveTableHelper(ConfigWrapper& config, TmcDevice& mcuTmc)
{
    TmcFieldHelper& fields = mcuTmc.fields();
    fields.setConfigField(config, "mslut0", 0xAAAAB554);
    fields.setConfigField(config, "mslut1", 0x4A9554AA);
    fields.setConfigField(config, "mslut2", 0x24492929);
    fields.setConfigField(config, "mslut3", 0x10104222);
    fields.setConfigField(config, "mslut4", 0xFBFFFFFF);
    fields.setConfigField(config, "mslut5", 0xB5BB777D);
    fields.setConfigField(config, "mslut6", 0x49295556);
    fields.setConfigField(config, "mslut7", 0x00404222);
    fields.setConfigField(config, "w0", 2);
    fields.setConfigField(config, "w1", 1);
    fields.setConfigField(config, "w2", 1);
    fields.setConfigField(config, "w3", 1);
    fields.setConfigField(config, "x1", 128);
    fields.setConfigField(config, "x2", 255);
    fields.setConfigField(config, "x3", 255);
    fields.setConfigField(config, "start_sin", 0);
    fields.setConfigField(config, "start_sin90", 247);
}

void tmcMicrostepHelper(ConfigWrapper& config, TmcDevice& mcuTmc)
{
    TmcFieldHelper& fields = mcuTmc.fields();
    const std::string stepperName = stepperNameFromConfig(config);
    if (!config.hasSection(stepperName))
        throw ConfigError(
            "Could not find config section '[" + stepperName +
            "]' required by tmc driver");
    const ConfigWrapper sconfig = config.getSection(stepperName);
    // upstream steps = {256:0, 128:1, ..., 1:8}
    static const std::pair<int64_t, int64_t> kSteps[] = {
        {256, 0}, {128, 1}, {64, 2}, {32, 3}, {16, 4},
        {8, 5},   {4, 6},   {2, 7},  {1, 8}};
    std::vector<std::pair<int64_t, int64_t>> choices(
        std::begin(kSteps), std::end(kSteps));
    // upstream getchoice parses int keys; "microsteps" may also be a
    // name like "16" — int choice covers config ints.
    const int64_t mres =
        sconfig.getChoice<int64_t, int64_t>("microsteps", choices);
    fields.setField("mres", mres);
    fields.setField("intpol",
                    config.getBoolOr("interpolate", true)
                        .value_or(true)
                    ? 1
                    : 0);
}

int64_t tmcTstepHelper(TmcDevice& mcuTmc, double velocity,
                       MCUStepper* stepper, ConfigWrapper& config)
{
    if (velocity <= 0.)
        return 0xfffff;
    double stepDist;
    if (stepper != nullptr) {
        stepDist = stepper->getStepDist();
    } else {
        const std::string full = config.getName();
        const auto sp = full.find(' ');
        const std::string stepperSection =
            sp == std::string::npos ? full : full.substr(sp + 1);
        ConfigWrapper sconfig =
            config.getSection(stepperSection);
        // upstream stepper.parse_step_distance(sconfig)
        const auto rot =
            parseStepDistance(sconfig, std::nullopt, true);
        stepDist = rot.first / rot.second;
    }
    const int64_t mres = mcuTmc.fields().getField("mres");
    const double stepDist256 = stepDist / (1 << mres);
    const double tmcFreq = mcuTmc.tmcFrequency().value_or(0.);
    const int64_t threshold = static_cast<int64_t>(
        tmcFreq * stepDist256 / velocity + .5);
    return std::max<int64_t>(0, std::min<int64_t>(0xfffff, threshold));
}

void tmcStealthchopHelper(ConfigWrapper& config, TmcDevice& mcuTmc)
{
    TmcFieldHelper& fields = mcuTmc.fields();
    bool enPwmMode = false;
    uint32_t tpwmthrs = 0xfffff;
    const auto velocity = config.getFloatOr(
        "stealthchop_threshold", std::nullopt, 0.);
    if (velocity.has_value()) {
        enPwmMode = true;
        tpwmthrs = static_cast<uint32_t>(
            tmcTstepHelper(mcuTmc, *velocity, nullptr, config));
    }
    fields.setField("tpwmthrs", tpwmthrs);
    const auto reg = fields.lookupRegister("en_pwm_mode");
    if (reg.has_value()) {
        fields.setField("en_pwm_mode", enPwmMode ? 1 : 0);
    } else {
        // TMC2208 uses en_spreadCycle
        fields.setField("en_spreadcycle", enPwmMode ? 0 : 1);
    }
}

void tmcVcoolthrsHelper(ConfigWrapper& config, TmcDevice& mcuTmc)
{
    TmcFieldHelper& fields = mcuTmc.fields();
    const auto velocity =
        config.getFloatOr("coolstep_threshold", std::nullopt, 0.);
    int64_t tcoolthrs = 0;
    if (velocity.has_value())
        tcoolthrs = tmcTstepHelper(mcuTmc, *velocity, nullptr, config);
    fields.setField("tcoolthrs", tcoolthrs);
}

void tmcVhighHelper(ConfigWrapper& config, TmcDevice& mcuTmc)
{
    TmcFieldHelper& fields = mcuTmc.fields();
    const auto velocity =
        config.getFloatOr("high_velocity_threshold", std::nullopt, 0.);
    int64_t thigh = 0;
    if (velocity.has_value())
        thigh = tmcTstepHelper(mcuTmc, *velocity, nullptr, config);
    fields.setField("thigh", thigh);
}

// ---------------------------------------------------------------------------
// TmcDriver
// ---------------------------------------------------------------------------

TmcDriver::TmcDriver(ConfigWrapper& config,
                     std::shared_ptr<TmcFieldHelper> fields,
                     std::shared_ptr<TmcDevice> mcuTmc,
                     std::unique_ptr<TmcCurrentHelper> currentHelper,
                     std::shared_ptr<TmcVirtualPinHelper> virtualPin,
                     std::vector<std::string> readRegisters,
                     TmcReadTranslate readTranslate)
    : PrinterObject(config.getPrinter())
    , config_(&config)
    , fields_(std::move(fields))
    , mcuTmc_(std::move(mcuTmc))
    , currentHelper_(std::move(currentHelper))
    , virtualPin_(std::move(virtualPin))
    , cmdHelper_(std::make_unique<TmcCommandHelper>(
          config, *mcuTmc_, *currentHelper_))
{
    cmdHelper_->setupRegisterDump(std::move(readRegisters),
                                  std::move(readTranslate));
}

StatusMap TmcDriver::getStatus(double eventtime)
{
    return cmdHelper_->getStatus(eventtime);
}

std::pair<std::optional<int64_t>, int> TmcDriver::getPhaseOffset() const
{
    return cmdHelper_->getPhaseOffset();
}

} // namespace tether::klipper::host
