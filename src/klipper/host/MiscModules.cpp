// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file MiscModules.cpp
 * @brief KLIPPY-068 — host port of klippy/extras/{canbus_ids,
 *        canbus_stats,duplicate_pin_override,samd_sercom,replicape}.py
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * bus.py is already covered by McuSpi.cpp/McuI2c.cpp (MCU_SPI,
 * MCU_SPI_from_config, resolve_bus_name, MCU_I2C, MCU_I2C_from_config);
 * its MCU_bus_digital_out helper has no master consumer and is not
 * duplicated here.
 */

#include "tether/klipper/host/MiscModules.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <format>
#include <map>
#include <tuple>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"

namespace tether::klipper::host {

namespace {

/// config.get_name().split()[-1].
std::string lastWord(const std::string& section)
{
    const size_t pos = section.find_last_of(" \t");
    return pos == std::string::npos ? section
                                    : section.substr(pos + 1);
}

PrinterPins* lookupPins(Printer* printer)
{
    if (!printer)
        return nullptr;
    auto obj = printer->lookupObject("pins", nullptr);
    return dynamic_cast<PrinterPins*>(obj.get());
}

/// Upstream mcu.get_printer_mcu(printer, name): 'mcu' or 'mcu <name>'.
Mcu* lookupPrinterMcu(Printer* printer, const std::string& name)
{
    if (!printer)
        return nullptr;
    const std::string objName = (name == "mcu") ? "mcu" : "mcu " + name;
    auto obj = printer->lookupObject(objName, nullptr);
    return dynamic_cast<Mcu*>(obj.get());
}

int64_t paramInt(const ResponseParams& params, const std::string& name)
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
        } catch (...) {
            return 0;
        }
    }
    return 0;
}

std::string paramString(const ResponseParams& params,
                        const std::string& name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return {};
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return {};
}

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

} // namespace

// ---------------------------------------------------------------------------
// canbus_ids.py — PrinterCANBus
// ---------------------------------------------------------------------------

PrinterCANBus::PrinterCANBus(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
}

int PrinterCANBus::addUuid(ConfigWrapper& config,
                           const std::string& canbusUuid,
                           const std::string& /*canbusIface*/)
{
    if (ids_.count(canbusUuid))
        throw ConfigError("Duplicate canbus_uuid");
    const int newId = static_cast<int>(ids_.size()) + kCanbusNodeIdFirst;
    ids_[canbusUuid] = newId;
    (void)config;
    return newId;
}

int PrinterCANBus::getNodeId(const std::string& canbusUuid) const
{
    auto it = ids_.find(canbusUuid);
    if (it == ids_.end()) {
        if (printer_)
            throw ConfigError("Unknown canbus_uuid " + canbusUuid);
        throw ConfigError("Unknown canbus_uuid " + canbusUuid);
    }
    return it->second;
}

// ---------------------------------------------------------------------------
// canbus_stats.py — PrinterCANBusStats
// ---------------------------------------------------------------------------

PrinterCANBusStats::PrinterCANBusStats(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
    , name_(lastWord(config.getName()))
{
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:shutdown", [this](const EventArgs&) -> StatusValue {
            handleShutdown();
            return statusNull();
        });
}

PrinterCANBusStats::~PrinterCANBusStats() = default;

void PrinterCANBusStats::handleShutdown()
{
    // Upstream copies status, rewrites bus_state to 'unknown' when set,
    // and stores it back (values may be stale after shutdown).
    if (busState_.has_value())
        busStateUnknown_ = true;
}

void PrinterCANBusStats::handleConnect()
{
    // Upstream: mcu_name = name or 'mcu ' + name.
    const std::string mcuName =
        (name_ == "mcu") ? "mcu" : "mcu " + name_;
    auto obj = printer_->lookupObject(mcuName, nullptr);
    mcu_ = dynamic_cast<Mcu*>(obj.get());
    if (!mcu_)
        throw ConfigError("canbus_stats '" + name_ +
                          "': mcu object not available");
    // Lookup status query command
    if (!mcu_->tryLookupCommand("get_canbus_status").has_value()) {
        auto cfgObj = printer_->lookupObject("configfile", nullptr);
        if (auto* pc = dynamic_cast<PrinterConfig*>(cfgObj.get()))
            pc->deprecateMcuCode(mcu_->name(), "get_canbus_status",
                                 mcu_->serial().version());
        return;
    }
    getCanbusStatusCmd_ = mcu_->lookupQueryCommand(
        "get_canbus_status",
        "canbus_status rx_error=%u tx_error=%u tx_retries=%u"
        " canbus_bus_state=%u");
    // Register usb_canbus_state message handling (usb->canbus bridge)
    if (mcu_->checkValidResponse("usb_canbus_state discard=%u")) {
        mcu_->registerSerialResponse(
            [this](const ResponseParams& params) {
                handleUsbCanbusState(params);
            },
            "usb_canbus_state discard=%u");
    }
    // Register periodic query timer (upstream register_timer(NOW)).
    queryTimer_ = reactor_->registerTimer(
        [this](double eventtime) { return queryEvent(eventtime); },
        Reactor::NOW);
}

void PrinterCANBusStats::handleUsbCanbusState(
    const ResponseParams& params)
{
    const int64_t discard = paramInt(params, "discard");
    if (discard)
        printer_->log("USB CANBUS bridge '" + name_ +
                      "' is discarding!");
    else
        printer_->log("USB CANBUS bridge '" + name_ +
                      "' is no longer discarding.");
}

double PrinterCANBusStats::queryEvent(double /*eventtime*/)
{
    // One-shot: the coroutine re-arms the timer when the query
    // completes (upstream query_event returns monotonic()+1 after the
    // blocking send).
    pendingQuery_ = queryTask(reactor_->monotonic());
    return Reactor::NEVER;
}

Task<void> PrinterCANBusStats::queryTask(double /*eventtime*/)
{
    if (getCanbusStatusCmd_) {
        auto params = co_await getCanbusStatusCmd_->send();
        const uint32_t prevRx = rxError_.value_or(0);
        const uint32_t prevTx = txError_.value_or(0);
        const uint32_t prevRetries = txRetries_.value_or(0);
        const uint32_t rx =
            prevRx + static_cast<uint32_t>(
                         static_cast<uint32_t>(paramInt(params, "rx_error")) -
                         prevRx);
        const uint32_t tx =
            prevTx + static_cast<uint32_t>(
                         static_cast<uint32_t>(paramInt(params, "tx_error")) -
                         prevTx);
        const uint32_t retries =
            prevRetries +
            static_cast<uint32_t>(
                static_cast<uint32_t>(paramInt(params, "tx_retries")) -
                prevRetries);
        rxError_ = rx;
        txError_ = tx;
        txRetries_ = retries;
        busState_ = static_cast<uint32_t>(paramInt(
            params, "canbus_bus_state"));
        busStateUnknown_ = false;
    }
    if (reactor_ && queryTimer_)
        reactor_->updateTimer(queryTimer_, reactor_->monotonic() + 1.);
    co_return;
}

StatusMap PrinterCANBusStats::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["rx_error"] = rxError_
                                ? statusInt(*rxError_)
                                : StatusValue{};
    res.items["tx_error"] = txError_
                                ? statusInt(*txError_)
                                : StatusValue{};
    res.items["tx_retries"] = txRetries_
                                  ? statusInt(*txRetries_)
                                  : StatusValue{};
    if (busStateUnknown_)
        res.items["bus_state"] = statusString("unknown");
    else if (busState_)
        res.items["bus_state"] = statusInt(*busState_);
    else
        res.items["bus_state"] = StatusValue{};
    return res;
}

std::pair<bool, std::string> PrinterCANBusStats::stats(double /*eventtime*/)
{
    if (!rxError_.has_value())
        return {false, {}};
    const std::string busState =
        busStateUnknown_
            ? "unknown"
            : (busState_ ? std::to_string(*busState_) : "None");
    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "canstat_%s: bus_state=%s rx_error=%u tx_error=%u"
                  " tx_retries=%u",
                  name_.c_str(), busState.c_str(), *rxError_, *txError_,
                  *txRetries_);
    return {false, buf};
}

// ---------------------------------------------------------------------------
// duplicate_pin_override.py — PrinterDupPinOverride
// ---------------------------------------------------------------------------

PrinterDupPinOverride::PrinterDupPinOverride(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    auto ppinsObj = printer ? printer->lookupObject("pins", nullptr)
                            : nullptr;
    auto* ppins = dynamic_cast<PrinterPins*>(ppinsObj.get());
    if (!ppins)
        throw ConfigError("duplicate_pin_override requires 'pins'");
    // Upstream config.getlist('pins') — required, comma separated.
    for (const auto& pinDesc : config.getList("pins"))
        ppins->allowMultiUsePin(pinDesc);
}

// ---------------------------------------------------------------------------
// samd_sercom.py — SamdSERCOM
// ---------------------------------------------------------------------------

SamdSERCOM::SamdSERCOM(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    auto ppinsObj =
        printer ? printer->lookupObject("pins", nullptr) : nullptr;
    auto* ppins = dynamic_cast<PrinterPins*>(ppinsObj.get());
    if (!ppins)
        throw ConfigError("samd_sercom requires 'pins'");

    const std::string sercom = config.get("sercom");
    const std::string txPin = config.get("tx_pin");
    const std::string rxPin =
        config.getOr("rx_pin", std::nullopt).value_or("");
    const std::string clkPin = config.get("clk_pin");

    PinParams txParams = ppins->lookupPin(txPin);
    Mcu* mcu = dynamic_cast<Mcu*>(txParams.chip);
    if (!mcu)
        throw PinError(config.getName() +
                       ": sercom pins must be on an mcu");
    mcu->addConfigCmd(std::format(
        "set_sercom_pin bus={} sercom_pin_type=tx pin={}", sercom,
        txParams.pin));

    PinParams clkParams = ppins->lookupPin(clkPin);
    if (clkParams.chip != txParams.chip)
        throw PinError(config.getName() +
                       ": SERCOM pins must be on same mcu");
    mcu->addConfigCmd(std::format(
        "set_sercom_pin bus={} sercom_pin_type=clk pin={}", sercom,
        clkParams.pin));

    if (!rxPin.empty()) {
        PinParams rxParams = ppins->lookupPin(rxPin);
        if (rxParams.chip != txParams.chip)
            throw PinError(config.getName() +
                           ": SERCOM pins must be on same mcu");
        mcu->addConfigCmd(std::format(
            "set_sercom_pin bus={} sercom_pin_type=rx pin={}", sercom,
            rxParams.pin));
    }
}

// ---------------------------------------------------------------------------
// replicape.py — Replicape
// ---------------------------------------------------------------------------

// Upstream ReplicapeStepConfig — 'disable' maps to None.
int replicapeStepConfigValue(const std::string& name)
{
    static const std::map<std::string, int> kTable = {
        {"disable", -1},
        {"1", (1 << 7) | (1 << 5)},
        {"2", (1 << 7) | (1 << 5) | (1 << 6)},
        {"spread2", (1 << 5)},
        {"4", (1 << 7) | (1 << 5) | (1 << 4)},
        {"16", (1 << 7) | (1 << 5) | (1 << 6) | (1 << 4)},
        {"spread4", (1 << 5) | (1 << 4)},
        {"spread16", (1 << 7)},
        {"stealth4", (1 << 7) | (1 << 6)},
        {"stealth16", 0}};
    const auto it = kTable.find(name);
    if (it == kTable.end())
        throw ConfigError("Invalid choice '" + name +
                          "' for microstep_mode");
    return it->second;
}

Replicape::Replicape(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
{
    PrinterPins* ppins = lookupPins(printer_);
    if (!ppins)
        throw ConfigError("replicape requires 'pins'");
    ppins->registerChip("replicape", this);

    // revision: getchoice over ['B3'] (required).
    config.getChoice<std::string, std::string>(
        "revision", {{"B3", "B3"}});

    // host_mcu: mcu.get_printer_mcu(printer, config.get('host_mcu')).
    const std::string hostMcuName = config.get("host_mcu");
    hostMcu_ = lookupPrinterMcu(printer_, hostMcuName);
    if (!hostMcu_)
        throw ConfigError("replicape: host_mcu '" + hostMcuName +
                          "' did not produce an mcu object");

    // Setup enable pin (default '!gpio0_20').
    const std::string enablePin =
        config.getOr("enable_pin", std::string("!gpio0_20"))
            .value_or("!gpio0_20");
    enablePinObj_ = ppins->setupPin("digital_out", enablePin);
    mcuPwmEnable_ = dynamic_cast<IPin*>(enablePinObj_.get());
    if (!mcuPwmEnable_)
        throw PinError("replicape enable pin is not a pin object");
    mcuPwmEnable_->setupMaxDuration(0.);
    mcuPwmStartValue_ = mcuPwmShutdownValue_ = false;

    // Power pins (PCA9685 channels).
    static const std::pair<const char*, int> kPowerPins[] = {
        {"power_e", 5},   {"power_h", 3},        {"power_hotbed", 4},
        {"power_fan0", 7}, {"power_fan1", 8},    {"power_fan2", 9},
        {"power_fan3", 10}};
    for (const auto& [pinName, channel] : kPowerPins)
        pins_[pinName] = {PinKind::kPca9685, channel};
    // Servo shift-register bit indexes (upstream servo_pins).
    servoPins_["servo0"] = 3;
    servoPins_["servo1"] = 2;

    // Setup stepper config.
    std::vector<int> shiftRegisters = {1, 0, 0, 1, 1};
    static const char* kStepperNames[] = {"x", "y", "z", "e", "h"};
    for (int port = 0; port < 5; ++port) {
        const std::string prefix =
            std::string("stepper_") + kStepperNames[port] + "_";
        const std::string modeName = prefix + "microstep_mode";
        // Upstream getchoice(..., ReplicapeStepConfig, 'disable').
        const int64_t sc64 = config
                                 .getChoiceOr<std::string, int64_t>(
                                     modeName,
                                     {{"disable", -1},
                                      {"1", (1 << 7) | (1 << 5)},
                                      {"2", (1 << 7) | (1 << 5) | (1 << 6)},
                                      {"spread2", 1 << 5},
                                      {"4", (1 << 7) | (1 << 5) | (1 << 4)},
                                      {"16", (1 << 7) | (1 << 5) | (1 << 6) |
                                                 (1 << 4)},
                                      {"spread4", (1 << 5) | (1 << 4)},
                                      {"spread16", 1 << 7},
                                      {"stealth4", (1 << 7) | (1 << 6)},
                                      {"stealth16", 0}},
                                     std::string("disable"))
                                 .value_or(-1);
        int sc = static_cast<int>(sc64);
        if (sc == -1)
            continue;
        sc |= shiftRegisters[port];
        if (config.getBoolOr(prefix + "chopper_off_time_high", false)
                .value_or(false))
            sc |= 1 << 3;
        if (config.getBoolOr(prefix + "chopper_hysteresis_high", false)
                .value_or(false))
            sc |= 1 << 2;
        if (config.getBoolOr(prefix + "chopper_blank_time_high", true)
                .value_or(true))
            sc |= 1 << 1;
        shiftRegisters[port] = sc;
        const int channel = port + 11;
        // config.getfloat(name, above=0., maxval=REPLICAPE_MAX_CURRENT)
        const double cur = config.getFloat(
            prefix + "current", std::nullopt, kReplicapeMaxCurrent,
            0.);
        stepperDacs_[channel] = cur / kReplicapeMaxCurrent;
        pins_[prefix + "enable"] = {PinKind::kDacEnable, channel};
    }
    for (const auto& [pinName, kp] : pins_)
        enabledChannels_[kp.second] = false;

    srDisabled_.assign(shiftRegisters.rbegin(), shiftRegisters.rend());
    // Upstream: [i for i in [0,1,2] if 11+i in stepper_dacs]
    if (stepperDacs_.count(11) || stepperDacs_.count(12) ||
        stepperDacs_.count(13))
        shiftRegisters[0] &= ~1;
    // Upstream: [i for i in [3,4] if 11+i in stepper_dacs]
    if (stepperDacs_.count(14) || stepperDacs_.count(15))
        shiftRegisters[3] &= ~1;
    if (config.getBoolOr("standstill_power_down", false)
            .value_or(false) &&
        !stepperDacs_.empty())
        shiftRegisters[4] &= ~1;
    srEnabled_.assign(shiftRegisters.rbegin(), shiftRegisters.rend());

    // sr_spi_bus selection.
    std::string srSpiBus = "spidev1.1";
    if (!hostMcu_->isFileoutput() &&
        std::filesystem::exists(
            "/sys/devices/platform/ocp/481a0000.spi/spi_master/spi2"))
        srSpiBus = "spidev2.1";
    // Upstream MCU_SPI(host_mcu, sr_spi_bus, None, 0, 50000000).
    srSpi_ = std::make_shared<McuSpi>(*hostMcu_, srSpiBus, std::nullopt,
                                    0, 50000000);
    srSpi_->setupShutdownMsg(
        std::vector<uint8_t>(srDisabled_.begin(), srDisabled_.end()));
    srSpi_->spiSend(
        std::vector<uint8_t>(srDisabled_.begin(), srDisabled_.end()));
}

Replicape::~Replicape()
{
    // Upstream unregisters the pin chip implicitly via GC; mirror by
    // clearing the registry entry if the pins object is still alive.
    if (PrinterPins* ppins = lookupPins(printer_)) {
        // PrinterPins has no unregisterChip upstream either — the chip
        // map entry dies with the printer; nothing to do.
        (void)ppins;
    }
}

void Replicape::notePwmStartValue(int channel, double startValue,
                                  double shutdownValue)
{
    // Upstream |= (sticky OR across all pca9685 channels).
    mcuPwmStartValue_ = mcuPwmStartValue_ || startValue != 0.;
    mcuPwmShutdownValue_ = mcuPwmShutdownValue_ || shutdownValue != 0.;
    mcuPwmEnable_->setupStartValue(mcuPwmStartValue_,
                                   mcuPwmShutdownValue_);
    enabledChannels_[channel] = startValue != 0.;
}

void Replicape::notePwmEnable(double printTime, int channel,
                              bool isEnable)
{
    enabledChannels_[channel] = isEnable;
    // Check if need to set the pca9685 enable pin.
    const double peTime =
        std::max(printTime, lastPwmEnableTime_ + kReplicapePinMinTime);
    int onChannels = 0;
    for (const auto& [ch, en] : enabledChannels_)
        if (en)
            ++onChannels;
    if (onChannels == 0) {
        mcuPwmEnable_->setDigital(peTime, 0.);
        lastPwmEnableTime_ = peTime;
    } else if (isEnable && onChannels == 1) {
        mcuPwmEnable_->setDigital(peTime, 1.);
        lastPwmEnableTime_ = peTime;
    }
    // Check if need to set the stepper enable lines.
    if (!stepperDacs_.count(channel))
        return;
    int onDacs = 0;
    for (const auto& [ch, dac] : stepperDacs_)
        if (enabledChannels_.count(ch) && enabledChannels_.at(ch))
            ++onDacs;
    const std::vector<int>* sr = nullptr;
    if (onDacs == 0)
        sr = &srDisabled_;
    else if (isEnable && onDacs == 1)
        sr = &srEnabled_;
    else
        return;
    const int64_t clock = hostMcu_->printTimeToClock(printTime);
    srSpi_->spiSend(
        std::vector<uint8_t>(sr->begin(), sr->end()), clock, clock);
}

std::shared_ptr<PrinterObject> Replicape::setupPin(
    const std::string& pinType, const PinParams& params)
{
    const std::string& pin = params.pin;
    auto it = pins_.find(pin);
    if (it != pins_.end()) {
        if (it->second.first == PinKind::kPca9685)
            return std::make_shared<Pca9685Pwm>(*this, it->second.second,
                                                 pinType, params);
        return std::make_shared<ReplicapeDacEnable>(
            *this, it->second.second, pinType, params);
    }
    auto sit = servoPins_.find(pin);
    if (sit != servoPins_.end()) {
        // enable servo pins via shift registers
        const int index = sit->second;
        srEnabled_[index] |= 1;
        srDisabled_[index] |= 1;
        srSpi_->spiSend(
            std::vector<uint8_t>(srDisabled_.begin(), srDisabled_.end()));
        return std::make_shared<ReplicapeServoPwm>(*this, params);
    }
    throw PinError("Unknown replicape pin " + pin);
}

// ---------------------------------------------------------------------------
// replicape.pca9685_pwm
// ---------------------------------------------------------------------------

Pca9685Pwm::Pca9685Pwm(Replicape& replicape, int channel,
                       const std::string& pinType,
                       const PinParams& pinParams)
    : PrinterObject(replicape.printer())
    , replicape_(&replicape)
    , channel_(channel)
    , mcu_(replicape.hostMcu())
    , invert_(pinParams.invert != 0)
{
    if (pinType != "digital_out" && pinType != "pwm")
        throw PinError("Pin type not supported on replicape");
    startValue_ = shutdownValue_ = invert_ ? 1. : 0.;
    isEnable_ = startValue_ != 0.;
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void Pca9685Pwm::buildConfig()
{
    pwmMax_ = mcu_->serial().getConstantFloat("PCA9685_MAX");
    const int64_t cycleTicks = mcu_->secondsToClock(cycleTime_);
    mcu_->requestMoveQueueSlot();
    oid_ = mcu_->createOid();
    mcu_->addConfigCmd(std::format(
        "config_pca9685 oid={} bus={} addr={} channel={} cycle_ticks={}"
        " value={} default_value={} max_duration={}",
        oid_, kReplicapePca9685Bus, kReplicapePca9685Address, channel_,
        cycleTicks, static_cast<int>(startValue_ * pwmMax_),
        static_cast<int>(shutdownValue_ * pwmMax_),
        mcu_->secondsToClock(maxDuration_)));
    const uint32_t cmdQueue = mcu_->allocCommandQueue();
    setCmd_ = mcu_->lookupCommand(
        "queue_pca9685_out oid=%c clock=%u value=%hu", cmdQueue);
}

void Pca9685Pwm::setupCycleTime(double cycleTime, bool hardwarePwm)
{
    if (hardwarePwm)
        throw PinError("pca9685 does not support hardware_pwm parameter");
    if (cycleTime != cycleTime_) {
        // Upstream logging.info equivalent.
        if (Printer* p = replicape_->printer())
            p->log(std::format(
                "Ignoring pca9685 cycle time of {:.6f} (using {:.6f})",
                cycleTime, cycleTime_));
    }
}

void Pca9685Pwm::setupStartValue(double startValue,
                                 double shutdownValue)
{
    if (invert_) {
        startValue = 1. - startValue;
        shutdownValue = 1. - shutdownValue;
    }
    startValue_ = std::max(0., std::min(1., startValue));
    shutdownValue_ = std::max(0., std::min(1., shutdownValue));
    replicape_->notePwmStartValue(channel_, startValue_, shutdownValue_);
    isEnable_ = startValue_ != 0.;
}

void Pca9685Pwm::setPwm(double printTime, double value)
{
    const int64_t clock = mcu_->printTimeToClock(printTime);
    if (invert_)
        value = 1. - value;
    const int v = static_cast<int>(
        std::max(0., std::min(1., value)) * pwmMax_ + 0.5);
    const bool isEnable = v != 0;
    if (isEnable != isEnable_) {
        isEnable_ = isEnable;
        if (Reactor* r = replicape_->reactor()) {
            const double pt = printTime;
            const int ch = channel_;
            r->registerAsyncCallback(
                [this, pt, ch, ie = isEnable](double) {
                    replicape_->notePwmEnable(pt, ch, ie);
                });
        }
    }
    if (setCmd_)
        setCmd_->send({pi(oid_), pi(clock), pi(v)}, lastClock_, clock);
    lastClock_ = clock;
}

// ---------------------------------------------------------------------------
// replicape.ReplicapeDACEnable
// ---------------------------------------------------------------------------

ReplicapeDacEnable::ReplicapeDacEnable(Replicape& replicape, int channel,
                                       const std::string& pinType,
                                       const PinParams& pinParams)
    : PrinterObject(replicape.printer())
    , mcu_(replicape.hostMcu())
{
    if (pinType != "digital_out")
        throw PinError(
            "Replicape virtual enable pin must be digital_out");
    // Upstream raises on invert before creating the inner pwm object.
    if (pinParams.invert)
        throw PinError(
            "Replicape virtual enable pin can not be inverted");
    dacValue_ = replicape.stepperDacs().count(channel)
                    ? replicape.stepperDacs().at(channel)
                    : 0.;
    pwm_ = std::make_unique<Pca9685Pwm>(replicape, channel,
                                      "digital_out", pinParams);
}

void ReplicapeDacEnable::setDigital(double printTime, double value)
{
    pwm_->setPwm(printTime, value != 0. ? dacValue_ : 0.);
}

// ---------------------------------------------------------------------------
// replicape.servo_pwm
// ---------------------------------------------------------------------------

ReplicapeServoPwm::ReplicapeServoPwm(Replicape& replicape,
                                     const PinParams& pinParams)
    : PrinterObject(replicape.printer())
{
    hostMcu_ = replicape.hostMcu();
    const std::string& configName = pinParams.pin;
    std::string pwmchip = "pwmchip0";
    if (!hostMcu_->isFileoutput()) {
        // Upstream lists the EPWMSS pwm directory to find the pwmchip
        // number (stable on the BeagleBone Black).
        const std::string dir =
            "/sys/devices/platform/ocp/48302000.epwmss/48302200.pwm/pwm";
        bool found = false;
        std::error_code ec;
        for (const auto& de :
             std::filesystem::directory_iterator(dir, ec)) {
            const std::string fname = de.path().filename().string();
            if (fname.rfind("pwmchip", 0) == 0) {
                pwmchip = fname;
                found = true;
                break;
            }
        }
        if (!found)
            throw PinError("Replicape unable to determine pwmchip");
    }
    static const std::map<std::string,
                          std::tuple<std::string, std::string,
                                     std::string>>
        kServoPins = {
            {"servo0", {"/pwm0", "gpio0_30", "gpio1_18"}},
            {"servo1", {"/pwm1", "gpio3_17", "gpio1_19"}}};
    const auto it = kServoPins.find(configName);
    if (it == kServoPins.end())
        throw PinError("Unknown replicape pin " + configName);
    const std::string& pwmPin = std::get<0>(it->second);
    PinParams mod = pinParams;
    mod.pin = pwmchip + pwmPin;
    // Setup actual pwm pin using linux hardware pwm on host.
    mcuPwmObj_ = hostMcu_->setupPin("pwm", mod);
    mcuPwm_ = dynamic_cast<IPin*>(mcuPwmObj_.get());
    if (!mcuPwm_)
        throw PinError("replicape servo host pwm pin unavailable");
    // Reserve pins to warn user of conflicts.
    if (IPin* enable = replicape.mcuPwmEnable()) {
        Mcu* pruMcu = enable->getMcu();
        if (PrinterPins* ppins = lookupPins(replicape.printer())) {
            PinResolver& resolver =
                ppins->getPinResolver(pruMcu->name());
            resolver.reservePin(std::get<1>(it->second), configName);
            resolver.reservePin(std::get<2>(it->second), configName);
        }
    }
}

Mcu* ReplicapeServoPwm::getMcu() { return mcuPwm_->getMcu(); }
void ReplicapeServoPwm::setupMaxDuration(double maxDuration)
{
    mcuPwm_->setupMaxDuration(maxDuration);
}
void ReplicapeServoPwm::setupCycleTime(double cycleTime,
                                       bool /*hardwarePwm*/)
{
    mcuPwm_->setupCycleTime(cycleTime, true);
}
void ReplicapeServoPwm::setupStartValue(double startValue,
                                        double shutdownValue)
{
    mcuPwm_->setupStartValue(startValue, shutdownValue);
}
double ReplicapeServoPwm::nextAlignedPrintTime(double printTime,
                                               double allowEarly)
{
    return mcuPwm_->nextAlignedPrintTime(printTime, allowEarly);
}
void ReplicapeServoPwm::setPwm(double printTime, double value)
{
    mcuPwm_->setPwm(printTime, value);
}
void ReplicapeServoPwm::setDigital(double printTime, double value)
{
    mcuPwm_->setDigital(printTime, value);
}

// ---------------------------------------------------------------------------
// sx1509.py
// ---------------------------------------------------------------------------

namespace sx1509 {
const std::vector<uint8_t>& regION()
{
    // Upstream REG_I_ON.
    static const std::vector<uint8_t> v = {
        0x2A, 0x2D, 0x30, 0x33, 0x36, 0x3B, 0x40, 0x45,
        0x4A, 0x4D, 0x50, 0x53, 0x56, 0x5B, 0x5F, 0x65};
    return v;
}
} // namespace sx1509

Sx1509::Sx1509(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(printer_ ? &printer_->reactor() : nullptr)
    , name_(lastWord(config.getName()))
{
    i2c_ = mcuI2cFromConfig(config, std::nullopt, 400000,
                            /*asyncWriteOnly=*/true);
    mcu_ = &i2c_->getMcu();
    oid_ = i2c_->getOid();
    // Upstream ppins.register_chip("sx1509_" + name, self).
    if (printer_) {
        if (auto pobj = printer_->lookupObject("pins", nullptr)) {
            if (auto* ppins = dynamic_cast<PrinterPins*>(pobj.get()))
                ppins->registerChip("sx1509_" + name_, this);
        }
    }
    // Upstream reg_dict initial values (insertion order preserved in
    // kRegOrder for handle_connect).
    using namespace sx1509;
    regDict_ = {{kRegDir, 0xFFFF},
                {kRegData, 0},
                {kRegPullup, 0},
                {kRegPulldown, 0},
                {kRegInputDisable, 0},
                {kRegAnalogDriverEnable, 0}};
    for (uint8_t reg : sx1509::regION())
        regIOnDict_[reg] = 0;
    if (printer_) {
        printer_->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                handleConnect();
                return statusNull();
            });
    }
}

std::shared_ptr<PrinterObject> Sx1509::setupPin(
    const std::string& pinType, const PinParams& params)
{
    const bool isPinName = params.pin.rfind("PIN_", 0) == 0;
    if (pinType == "digital_out" && isPinName)
        return std::make_shared<Sx1509DigitalOut>(*this, params);
    if (pinType == "pwm" && isPinName)
        return std::make_shared<Sx1509Pwm>(*this, params);
    // Upstream error uses pin_params['pin'][0:4].
    throw PinError(std::format(
        "Wrong pin or incompatible type: {} with type {}! ",
        params.pin.substr(0, 4), pinType));
}

void Sx1509::handleConnect()
{
    // Reset the chip, Default RegClock/RegMisc 0x0.
    i2c_->i2cWrite({sx1509::kRegReset, 0x12});
    i2c_->i2cWrite({sx1509::kRegReset, 0x34});
    // Enable Oscillator.
    i2c_->i2cWrite({sx1509::kRegClock, static_cast<uint8_t>(1 << 6)});
    // Setup Clock Divider.
    i2c_->i2cWrite({sx1509::kRegMisc, static_cast<uint8_t>(1 << 4)});
    // Transfer all regs with their initial cached state (upstream
    // dict insertion order).
    static const int kRegOrder[] = {sx1509::kRegDir, sx1509::kRegData,
                                    sx1509::kRegPullup,
                                    sx1509::kRegPulldown,
                                    sx1509::kRegInputDisable,
                                    sx1509::kRegAnalogDriverEnable};
    for (int reg : kRegOrder)
        sendRegister(reg, mcu_->estimatedPrintTime(
                              printer_->reactor().monotonic()));
    for (uint8_t reg : sx1509::regION())
        sendRegister(reg, mcu_->estimatedPrintTime(
                              printer_->reactor().monotonic()));
}

void Sx1509::clearBitsInRegister(int reg, int bitmask)
{
    auto it = regDict_.find(reg);
    if (it != regDict_.end())
        it->second &= ~bitmask;
    else {
        auto jt = regIOnDict_.find(reg);
        if (jt != regIOnDict_.end())
            jt->second &= ~bitmask;
    }
}

void Sx1509::setBitsInRegister(int reg, int bitmask)
{
    auto it = regDict_.find(reg);
    if (it != regDict_.end())
        it->second |= bitmask;
    else {
        auto jt = regIOnDict_.find(reg);
        if (jt != regIOnDict_.end())
            jt->second |= bitmask;
    }
}

void Sx1509::setRegister(int reg, int value)
{
    auto it = regDict_.find(reg);
    if (it != regDict_.end())
        it->second = value;
    else {
        auto jt = regIOnDict_.find(reg);
        if (jt != regIOnDict_.end())
            jt->second = value;
    }
}

void Sx1509::sendRegister(int reg, double printTime)
{
    std::vector<uint8_t> data;
    data.push_back(static_cast<uint8_t>(reg & 0xFF));
    auto it = regDict_.find(reg);
    if (it != regDict_.end()) {
        // Word register.
        data.push_back(static_cast<uint8_t>((it->second >> 8) & 0xFF));
        data.push_back(static_cast<uint8_t>(it->second & 0xFF));
    } else {
        auto jt = regIOnDict_.find(reg);
        if (jt != regIOnDict_.end())
            // Byte register.
            data.push_back(static_cast<uint8_t>(jt->second & 0xFF));
    }
    const int64_t clock = mcu_->printTimeToClock(printTime);
    i2c_->i2cWriteNoack(data, lastClock_, clock);
    lastClock_ = clock;
}

// ---------------------------------------------------------------------------
// SX1509_digital_out
// ---------------------------------------------------------------------------

Sx1509DigitalOut::Sx1509DigitalOut(Sx1509& sx1509,
                                   const PinParams& pinParams)
    : PrinterObject(sx1509.printer())
    , sx1509_(&sx1509)
    , mcu_(sx1509.getMcu())
    , invert_(pinParams.invert != 0)
    , startValue_(invert_)
    , shutdownValue_(invert_)
    , maxDuration_(2.)
{
    // pin name "PIN_<n>" — upstream int(pin.split('_')[1]).
    const auto us = pinParams.pin.find('_');
    sxPin_ = us == std::string::npos
                 ? 0
                 : std::stoi(pinParams.pin.substr(us + 1));
    bitmask_ = 1 << sxPin_;
    mcu_->registerConfigCallback([this] { buildConfig(); });
    // Set direction to output.
    sx1509_->clearBitsInRegister(sx1509::kRegDir, bitmask_);
}

void Sx1509DigitalOut::buildConfig()
{
    if (maxDuration_ != 0.)
        throw PinError("SX1509 pins are not suitable for heaters");
}

void Sx1509DigitalOut::setupStartValue(double startValue,
                                       double shutdownValue)
{
    startValue_ = (startValue != 0.) != invert_;
    shutdownValue_ = invert_;
    (void)shutdownValue;
    // Update the register now so the SX1509 class writes it during
    // handle_connect.
    if (startValue_)
        sx1509_->setBitsInRegister(sx1509::kRegData, bitmask_);
    else
        sx1509_->clearBitsInRegister(sx1509::kRegData, bitmask_);
}

void Sx1509DigitalOut::setDigital(double printTime, double value)
{
    if (static_cast<int>(value) != 0 != invert_)
        sx1509_->setBitsInRegister(sx1509::kRegData, bitmask_);
    else
        sx1509_->clearBitsInRegister(sx1509::kRegData, bitmask_);
    sx1509_->sendRegister(sx1509::kRegData, printTime);
}

// ---------------------------------------------------------------------------
// SX1509_pwm
// ---------------------------------------------------------------------------

Sx1509Pwm::Sx1509Pwm(Sx1509& sx1509, const PinParams& pinParams)
    : PrinterObject(sx1509.printer())
    , sx1509_(&sx1509)
    , mcu_(sx1509.getMcu())
    , invert_(pinParams.invert != 0)
    , startValue_(invert_ ? 1. : 0.)
    , shutdownValue_(invert_ ? 1. : 0.)
    , maxDuration_(2.)
    , hardwarePwm_(false)
    , pwmMax_(0.)
    , cycleTime_(0.)
{
    const auto us = pinParams.pin.find('_');
    sxPin_ = us == std::string::npos
                 ? 0
                 : std::stoi(pinParams.pin.substr(us + 1));
    bitmask_ = 1 << sxPin_;
    iOnReg_ = sx1509::regION().at(sxPin_);
    mcu_->registerConfigCallback([this] { buildConfig(); });
    // Set required registers.
    sx1509_->setBitsInRegister(sx1509::kRegInputDisable, bitmask_);
    sx1509_->clearBitsInRegister(sx1509::kRegPullup, bitmask_);
    sx1509_->clearBitsInRegister(sx1509::kRegDir, bitmask_);
    sx1509_->setBitsInRegister(sx1509::kRegAnalogDriverEnable,
                               bitmask_);
    sx1509_->clearBitsInRegister(sx1509::kRegData, bitmask_);
}

void Sx1509Pwm::buildConfig()
{
    if (!hardwarePwm_)
        throw PinError("SX1509_pwm must have hardware_pwm enabled");
    if (maxDuration_ != 0.)
        throw PinError("SX1509 pins are not suitable for heaters");
}

void Sx1509Pwm::setupCycleTime(double cycleTime, bool hardwarePwm)
{
    cycleTime_ = cycleTime;
    hardwarePwm_ = hardwarePwm;
}

void Sx1509Pwm::setupStartValue(double startValue,
                                double shutdownValue)
{
    if (invert_) {
        startValue = 1. - startValue;
        shutdownValue = 1. - shutdownValue;
    }
    startValue_ = std::max(0., std::min(1., startValue));
    shutdownValue_ = std::max(0., std::min(1., shutdownValue));
    sx1509_->setRegister(
        iOnReg_, static_cast<uint8_t>(
                     ~static_cast<int>(255. * startValue_) & 0xFF));
}

void Sx1509Pwm::setPwm(double printTime, double value)
{
    int regValue;
    if (!invert_)
        regValue = ~static_cast<int>(255. * value);
    else
        regValue = static_cast<int>(255. * value) & 0xFF;
    sx1509_->setRegister(iOnReg_, regValue);
    sx1509_->sendRegister(iOnReg_, printTime);
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerMiscModules(ModuleRegistry& registry)
{
    // canbus_ids.load_config — [canbus_ids] singleton.
    registry.registerModule(
        "canbus_ids", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterCANBus>(config);
        });

    // canbus_stats.load_config_prefix — [canbus_stats NAME].
    registry.registerModule(
        "canbus_stats", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterCANBusStats>(config);
        });

    // duplicate_pin_override.load_config — [duplicate_pin_override].
    registry.registerModule(
        "duplicate_pin_override", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterDupPinOverride>(config);
        });

    // samd_sercom.load_config_prefix — [samd_sercom NAME].
    registry.registerModule(
        "samd_sercom", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<SamdSERCOM>(config);
        });

    // replicape.load_config — [replicape].
    registry.registerModule(
        "replicape", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<Replicape>(config);
        });

    // sx1509.load_config_prefix — [sx1509 NAME].
    registry.registerModule(
        "sx1509", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<Sx1509>(config);
        });
}

} // namespace tether::klipper::host
