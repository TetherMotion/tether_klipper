#include "tether/klipper/host/McuSpi.hpp"

#include <algorithm>
#include <cstdio>
#include <format>
#include <sstream>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/protocol/DataDictionary.hpp"

namespace tether::klipper::host {

namespace {

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

protocol::ParamValue pb(const std::vector<uint8_t>& bytes)
{
    protocol::ParamValue pv;
    pv.bytes = bytes;
    pv.isInteger = false;
    return pv;
}

std::string hexEncode(const std::vector<uint8_t>& data)
{
    std::string out;
    out.reserve(data.size() * 2);
    char buf[3];
    for (uint8_t b : data) {
        std::snprintf(buf, sizeof(buf), "%02x", b);
        out += buf;
    }
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// resolve_bus_name (upstream bus.py)
// ---------------------------------------------------------------------------

std::string resolveBusName(Mcu& mcu, const std::string& param,
                           const std::optional<std::string>& bus)
{
    // Find enumerations for the given bus (param, else 'bus').
    const protocol::Enumeration* enums = nullptr;
    for (const auto& e : mcu.serial().enumerations())
        if (e.name == param) {
            enums = &e;
            break;
        }
    if (!enums)
        for (const auto& e : mcu.serial().enumerations())
            if (e.name == "bus") {
                enums = &e;
                break;
            }
    if (!enums) {
        if (!bus.has_value())
            return "0";
        return *bus;
    }
    // Verify bus is a valid enumeration.
    Printer* printer = mcu.printer();
    PrinterPins* ppins = nullptr;
    if (printer) {
        auto pinsObj = printer->lookupObject("pins", nullptr);
        ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    }
    const std::string mcuName = mcu.name();
    std::string resolved;
    if (!bus.has_value()) {
        // Find the key whose value is 0.
        for (const auto& entry : enums->entries)
            if (entry.start == 0 && entry.count == 1) {
                resolved = entry.key;
                break;
            }
        if (resolved.empty())
            throw PinError("Must specify " + param + " on mcu '" +
                           mcuName + "'");
    } else {
        resolved = *bus;
        bool found = false;
        for (const auto& entry : enums->entries)
            if (entry.key == resolved)
                found = true;
        if (!found)
            throw PinError("Unknown " + param + " '" + resolved + "'");
    }
    // Check for reserved bus pins.
    for (const auto& [cname, cval] : mcu.serial().constants()) {
        const std::string prefix = "BUS_PINS_";
        if (std::holds_alternative<std::string>(cval) &&
            cname.rfind(prefix, 0) == 0 &&
            cname.substr(prefix.size()) == resolved) {
            const std::string& reservePins =
                std::get<std::string>(cval);
            if (ppins) {
                // Upstream: for pin in value.split(','):
                //     pin_resolver.reserve_pin(pin, bus)
                std::string cur;
                std::istringstream ss(reservePins);
                while (std::getline(ss, cur, ','))
                    if (!cur.empty())
                        ppins->getPinResolver(mcuName)
                            .reservePin(cur, resolved);
            }
        }
    }
    return resolved;
}

// ---------------------------------------------------------------------------
// MCU_SPI (upstream bus.MCU_SPI)
// ---------------------------------------------------------------------------

McuSpi::McuSpi(Mcu& mcu, std::optional<std::string> bus,
               std::optional<std::string> pin, int mode, int speed,
               std::optional<std::array<std::string, 3>> swPins,
               bool csActiveHigh)
    : mcu_(mcu)
    , bus_(std::move(bus))
    , pin_(std::move(pin))
    , mode_(mode)
    , speed_(speed)
    , swPins_(std::move(swPins))
    , csActiveHigh_(csActiveHigh)
{
    oid_ = mcu_.createOid();
    if (!pin_.has_value())
        mcu_.addConfigCmd(
            std::format("config_spi_without_cs oid={}", oid_));
    else
        mcu_.addConfigCmd(std::format(
            "config_spi oid={} pin={} cs_active_high={}", oid_, *pin_,
            csActiveHigh_ ? 1 : 0));
    // Generate SPI bus config message
    if (swPins_.has_value()) {
        configFmt_ = std::format(
            "spi_set_software_bus oid={} miso_pin={} mosi_pin={}"
            " sclk_pin={} mode={} rate={}",
            oid_, (*swPins_)[0], (*swPins_)[1], (*swPins_)[2], mode_,
            speed_);
        configFmtTicks_ = std::format(
            "spi_set_sw_bus oid={} miso_pin={} mosi_pin={} sclk_pin={}"
            " mode={} pulse_ticks=%d",
            oid_, (*swPins_)[0], (*swPins_)[1], (*swPins_)[2], mode_);
    } else {
        configFmt_ = std::format(
            "spi_set_bus oid={} spi_bus=%s mode={} rate={}", oid_, mode_,
            speed_);
    }
    cmdQueue_ = mcu_.allocCommandQueue();
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void McuSpi::setupShutdownMsg(const std::vector<uint8_t>& shutdownSeq)
{
    const int shutdownOid = mcu_.createOid();
    mcu_.addConfigCmd(std::format(
        "config_spi_shutdown oid={} spi_oid={} shutdown_msg={}",
        shutdownOid, oid_, hexEncode(shutdownSeq)));
}

void McuSpi::buildConfig()
{
    if (!configFmtResolved_) {
        if (configFmt_.find('%') != std::string::npos) {
            const std::string bus =
                resolveBusName(mcu_, "spi_bus", bus_);
            char buf[256];
            std::snprintf(buf, sizeof(buf), configFmt_.c_str(),
                          bus.c_str());
            configFmt_ = buf;
        }
        if (!configFmtTicks_.empty()) {
            const std::string swCmd =
                "spi_set_sw_bus oid=%c miso_pin=%u mosi_pin=%u"
                " sclk_pin=%u mode=%u pulse_ticks=%u";
            if (mcu_.tryLookupCommand(swCmd).has_value()) {
                const int64_t pulseTicks =
                    mcu_.secondsToClock(1. / speed_);
                configFmt_ = configFmtTicks_;
                const size_t pos = configFmt_.find("%d");
                if (pos != std::string::npos)
                    configFmt_.replace(pos, 2,
                                       std::to_string(pulseTicks));
            } else {
                // Upstream: configfile.deprecate_mcu_code(mcu,
                // 'spi_set_sw_bus') — warn that the MCU firmware lacks
                // the software-bus command.
                if (Printer* printer = mcu_.printer()) {
                    auto cfgObj =
                        printer->lookupObject("configfile", nullptr);
                    if (auto* pc =
                            dynamic_cast<PrinterConfig*>(cfgObj.get()))
                        pc->deprecateMcuCode(
                            mcu_.name(), "spi_set_sw_bus",
                            mcu_.serial().version());
                }
            }
        }
        configFmtResolved_ = true;
    }
    mcu_.addConfigCmd(configFmt_);
    spiSendCmd_ = mcu_.lookupCommand("spi_send oid=%c data=%*s",
                                     cmdQueue_);
    spiTransferCmd_ = mcu_.lookupQueryCommand(
        "spi_transfer oid=%c data=%*s",
        "spi_transfer_response oid=%c response=%*s",
        static_cast<uint8_t>(oid_), cmdQueue_);
}

void McuSpi::spiSend(const std::vector<uint8_t>& data, int64_t minClock,
                     int64_t reqClock)
{
    if (!spiSendCmd_) {
        // Send setup message via mcu initialization.
        mcu_.addConfigCmd(std::format(
            "spi_send oid={} data={}", oid_, hexEncode(data)), true);
        return;
    }
    spiSendCmd_->send({pi(oid_), pb(data)}, minClock, reqClock);
}

Task<ResponseParams> McuSpi::spiTransfer(const std::vector<uint8_t>& data,
                                         int64_t minClock,
                                         int64_t reqClock)
{
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{pi(oid_), pb(data)};
    co_return co_await spiTransferCmd_->send(args, minClock, reqClock);
}

Task<ResponseParams> McuSpi::spiTransferWithPreface(
    const std::vector<uint8_t>& prefaceData,
    const std::vector<uint8_t>& data, int64_t minClock, int64_t reqClock)
{
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> prefaceArgs{
        pi(oid_), pb(prefaceData)};
    const std::vector<protocol::ParamValue> args{pi(oid_), pb(data)};
    co_return co_await spiTransferCmd_->sendWithPreface(
        *spiSendCmd_, prefaceArgs, args, minClock, reqClock);
}

// ---------------------------------------------------------------------------
// MCU_SPI_from_config (upstream bus.MCU_SPI_from_config)
// ---------------------------------------------------------------------------

std::shared_ptr<McuSpi> mcuSpiFromConfig(
    ConfigWrapper& config, int mode, const std::string& pinOption,
    int defaultSpeed, const std::optional<std::string>& shareType,
    bool csActiveHigh)
{
    Printer* printer = config.getPrinter();
    PrinterPins* ppins = nullptr;
    if (printer) {
        auto pinsObj = printer->lookupObject("pins", nullptr);
        ppins = dynamic_cast<PrinterPins*>(pinsObj.get());
    }
    if (!ppins)
        throw PinError("pins object not available");

    // Determine pin from config.
    const std::string csPinDesc = config.get(pinOption);
    PinParams csPinParams = ppins->lookupPin(csPinDesc, false, false,
                                             shareType);
    std::optional<std::string> pin;
    if (csPinParams.pin != "None") {
        pin = csPinParams.pin;
    } else {
        ppins->resetPinSharing(csPinParams);
        pin = std::nullopt;
    }

    // Load bus parameters.
    Mcu* mcu = dynamic_cast<Mcu*>(csPinParams.chip);
    if (!mcu)
        throw PinError(config.getName() +
                       ": spi pins must be on an mcu");
    const int speed = static_cast<int>(
        config.getIntOr("spi_speed", defaultSpeed, 100000)
            .value_or(defaultSpeed));
    std::optional<std::string> bus;
    std::optional<std::array<std::string, 3>> swPins;
    if (config.getOr("spi_software_sclk_pin", std::nullopt)
            .has_value()) {
        static const char* kSwNames[] = {"spi_software_miso_pin",
                                         "spi_software_mosi_pin",
                                         "spi_software_sclk_pin"};
        std::array<std::string, 3> names;
        for (int i = 0; i < 3; ++i) {
            PinParams swParams = ppins->lookupPin(
                config.get(kSwNames[i]), false, false, kSwNames[i]);
            if (swParams.chip != mcu)
                throw PinError(config.getName() +
                               ": spi pins must be on same mcu");
            names[i] = swParams.pin;
        }
        swPins = names;
        bus = std::nullopt;
    } else {
        bus = config.getOr("spi_bus", std::nullopt);
    }
    return std::make_shared<McuSpi>(*mcu, bus, pin, mode, speed, swPins,
                                    csActiveHigh);
}

} // namespace tether::klipper::host
