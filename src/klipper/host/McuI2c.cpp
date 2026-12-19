// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file McuI2c.cpp
 * @brief Port of klippy/extras/bus.py MCU_I2C + MCU_I2C_from_config
 *        (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
 */

#include "tether/klipper/host/McuI2c.hpp"

#include <cstdio>
#include <format>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSpi.hpp" // resolveBusName
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"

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

std::vector<protocol::ParamValue> paramsFor(int oid,
                                            const std::vector<uint8_t>& data)
{
    return {pi(oid), pb(data)};
}

/// Upstream params["i2c_bus_status"] — string enum in the response.
std::string busStatus(const ResponseParams& params)
{
    auto it = params.items.find("i2c_bus_status");
    if (it == params.items.end())
        return {};
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return {};
}

std::string responseBytes(const ResponseParams& params)
{
    auto it = params.items.find("response");
    if (it == params.items.end())
        return {};
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return {};
}

/// Coroutine sleep until an absolute reactor monotonic time
/// (same pattern as Heaters.cpp / MotionQueuing).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    // Capture done by value: the timer may fire after this coroutine's
    // frame (and its `done` local) is gone.
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

} // namespace

// ---------------------------------------------------------------------------
// MCU_I2C (upstream bus.MCU_I2C)
// ---------------------------------------------------------------------------

McuI2c::McuI2c(Mcu& mcu, std::optional<std::string> bus, int addr,
               int speed, std::optional<std::array<std::string, 2>> swPins,
               bool asyncWriteOnly)
    : mcu_(mcu)
    , bus_(std::move(bus))
    , i2cAddress_(addr)
    , speed_(speed)
    , asyncWriteOnly_(asyncWriteOnly)
{
    oid_ = mcu_.createOid();
    mcu_.addConfigCmd(std::format("config_i2c oid={}", oid_));
    // Generate I2C bus config message
    if (swPins.has_value()) {
        configFmt_ = std::format(
            "i2c_set_software_bus oid={} scl_pin={} sda_pin={}"
            " rate={} address={}",
            oid_, (*swPins)[0], (*swPins)[1], speed_, addr);
        configFmtTicks_ = std::format(
            "i2c_set_sw_bus oid={} scl_pin={} sda_pin={}"
            " pulse_ticks=%d address={}",
            oid_, (*swPins)[0], (*swPins)[1], addr);
    } else {
        configFmt_ = std::format(
            "i2c_set_bus oid={} i2c_bus=%s rate={} address={}", oid_,
            speed_, addr);
    }
    cmdQueue_ = mcu_.allocCommandQueue();
    mcu_.registerConfigCallback([this] { buildConfig(); });
    // Upstream registers klippy:connect -> _handle_connect so i2c_write
    // calls issued during config init flush after the bus is configured.
    // master's config exchange is async, so klippy:connect fires before
    // build_config ran; the post-init callback is the point where the
    // config commands are already on the wire (upstream ordering).
    mcu_.registerPostInitCallback([this] { handleConnect(); });
    if (mcu_.isConfigDone())
        handleConnect();
}

void McuI2c::handleConnect()
{
    for (const auto& data : pendingWrites_)
        i2cWrite(data);
    pendingWrites_.clear();
}

void McuI2c::buildConfig()
{
    if (!configFmtResolved_) {
        if (configFmt_.find('%') != std::string::npos) {
            const std::string bus =
                resolveBusName(mcu_, "i2c_bus", bus_);
            char buf[256];
            std::snprintf(buf, sizeof(buf), configFmt_.c_str(),
                          bus.c_str());
            configFmt_ = buf;
        }
        if (!configFmtTicks_.empty()) {
            const std::string swCmd =
                "i2c_set_sw_bus oid=%c scl_pin=%u sda_pin=%u"
                " pulse_ticks=%u address=%u";
            if (mcu_.tryLookupCommand(swCmd).has_value()) {
                const int64_t pulseTicks =
                    mcu_.secondsToClock(1. / speed_ / 2.);
                configFmt_ = configFmtTicks_;
                const size_t pos = configFmt_.find("%d");
                if (pos != std::string::npos)
                    configFmt_.replace(pos, 2,
                                       std::to_string(pulseTicks));
            } else {
                // Upstream: configfile.deprecate_mcu_code(mcu,
                // 'i2c_set_sw_bus').
                if (Printer* printer = mcu_.printer()) {
                    auto cfgObj =
                        printer->lookupObject("configfile", nullptr);
                    if (auto* pc =
                            dynamic_cast<PrinterConfig*>(cfgObj.get()))
                        pc->deprecateMcuCode(mcu_.name(),
                                             "i2c_set_sw_bus",
                                             mcu_.serial().version());
                }
            }
        }
        configFmtResolved_ = true;
    }
    mcu_.addConfigCmd(configFmt_);

    const std::string readCmd =
        "i2c_read oid=%c reg=%*s read_len=%u";
    if (mcu_.tryLookupCommand(readCmd).has_value()) {
        // New-style split i2c_read/i2c_write commands.
        i2cWriteCmd_ = mcu_.lookupCommand("i2c_write oid=%c data=%*s",
                                          cmdQueue_);
        i2cWriteOnlyCmd_ = i2cWriteCmd_;
        i2cReadCmd_ = mcu_.lookupQueryCommand(
            readCmd, "i2c_read_response oid=%c response=%*s",
            static_cast<uint8_t>(oid_), cmdQueue_);
        // Upstream deprecates i2c_transfer on this firmware.
        if (Printer* printer = mcu_.printer()) {
            auto cfgObj = printer->lookupObject("configfile", nullptr);
            if (auto* pc = dynamic_cast<PrinterConfig*>(cfgObj.get()))
                pc->deprecateMcuCode(mcu_.name(), "i2c_transfer",
                                     mcu_.serial().version());
        }
    } else {
        // Legacy i2c_transfer command/response pair.
        i2cTransferCmd_ = mcu_.lookupQueryCommand(
            "i2c_transfer oid=%c write=%*s read_len=%u",
            "i2c_response oid=%c i2c_bus_status=%c response=%*s",
            static_cast<uint8_t>(oid_), cmdQueue_);
        i2cWriteOnlyCmd_ = mcu_.lookupCommand(
            "i2c_transfer oid=%c write=%*s read_len=%u", cmdQueue_);
        if (mcu_.isFileoutput()) {
            // Upstream swaps in the fire-and-forget command so reads
            // return nothing in debug mode.
            fileoutputWriteOnly_ = true;
        }
        if (asyncWriteOnly_) {
            asyncStatusHandle_ = mcu_.registerSerialResponse(
                [this](const ResponseParams& params) {
                    asyncWriteStatus(params);
                },
                "i2c_response oid=%c i2c_bus_status=%c response=%*s",
                static_cast<uint8_t>(oid_));
        }
    }
    configured_ = true;
}

void McuI2c::asyncWriteStatus(const ResponseParams& params)
{
    const std::string status = busStatus(params);
    if (status == "SUCCESS" || status.empty())
        return;
    std::string err = "MCU '" + mcu_.name() + "' I2C request to addr " +
                      std::to_string(i2cAddress_) +
                      " reports error " + status;
    if (Printer* printer = mcu_.printer())
        printer->log(err);
}

void McuI2c::i2cWriteNoack(const std::vector<uint8_t>& data,
                           int64_t minClock, int64_t reqClock)
{
    if (asyncWriteOnly_) {
        if (i2cWriteOnlyCmd_)
            i2cWriteOnlyCmd_->send(
                {pi(oid_), pb(data), pi(0)}, minClock, reqClock);
        return;
    }
    if (i2cWriteCmd_)
        i2cWriteCmd_->send({pi(oid_), pb(data)}, minClock, reqClock);
}

void McuI2c::i2cWrite(const std::vector<uint8_t>& data, int64_t minClock,
                      int64_t reqClock, bool /*retry*/)
{
    if (!configured_) {
        // Upstream queues writes made before build_config ran.
        pendingWrites_.push_back(data);
        return;
    }
    if (asyncWriteOnly_) {
        i2cWriteNoack(data, minClock, reqClock);
        return;
    }
    if (i2cTransferCmd_ && !fileoutputWriteOnly_) {
        // Legacy i2c_transfer path: upstream blocks on the response.
        // Schedule the transfer; i2cTransfer performs the bus-status
        // check (invoke_shutdown on error) when it completes.
        auto task = i2cTransfer(data, 0, minClock, reqClock);
        task.detach();
        return;
    }
    if (i2cWriteCmd_) {
        i2cWriteCmd_->sendWaitAck({pi(oid_), pb(data)}, minClock, reqClock);
        return;
    }
    if (i2cWriteOnlyCmd_)
        i2cWriteOnlyCmd_->send({pi(oid_), pb(data), pi(0)}, minClock,
                               reqClock);
}

Task<ResponseParams> McuI2c::i2cWriteAsync(std::vector<uint8_t> data,
                                          int64_t minClock,
                                          int64_t reqClock, bool retry)
{
    if (!configured_) {
        pendingWrites_.push_back(data);
        ResponseParams params;
        co_return params;
    }
    if (asyncWriteOnly_ || i2cWriteCmd_) {
        // New-style i2c_write command is fire-and-forget (send_wait_ack
        // equivalent — no response on the wire).
        i2cWrite(data, minClock, reqClock, retry);
        ResponseParams params;
        co_return params;
    }
    co_return co_await i2cTransfer(data, 0, minClock, reqClock, retry);
}

Task<ResponseParams> McuI2c::i2cRead(std::vector<uint8_t> write,
                                    uint32_t readLen, bool retry)
{
    co_return co_await i2cTransfer(write, readLen, 0, 0, retry);
}

Task<ResponseParams> McuI2c::i2cTransfer(std::vector<uint8_t> write,
                                        uint32_t readLen, int64_t minClock,
                                        int64_t reqClock, bool retry)
{
    if (asyncWriteOnly_)
        throw McuError("I2C dev is write only");
    // Serialize transfers on this bus: response matching is keyed on
    // (name, oid) and completes every pending waiter, so two
    // outstanding i2c_response waiters would cross-deliver params.
    // Upstream never overlaps them (each transfer blocks), hence the
    // FIFO chain.
    Printer* xferPrinter = mcu_.printer();
    std::shared_ptr<Completion<void>> xferPrev;
    std::shared_ptr<Completion<void>> xferMine;
    if (xferPrinter) {
        xferPrev = transferTail_;
        xferMine =
            std::make_shared<Completion<void>>(xferPrinter->reactor());
        transferTail_ = xferMine;
    }
    struct XferCompleter {
        std::shared_ptr<Completion<void>> c;
        ~XferCompleter()
        {
            if (c)
                c->complete();
        }
    } xferGuard{xferMine};
    if (xferPrev)
        co_await *xferPrev;
    // Upstream i2c_transfer has no _configured gate: its config exchange
    // runs synchronously ahead of the klippy:connect handlers, so reads
    // issued at connect time are already ordered after i2c_set_bus on
    // the wire.  master's exchange is async — hold the transfer until
    // build_config ran.  configured_ flips inside finalizeConfig, and
    // the config commands are sent later in the same reply callback,
    // so no i2c command can overtake i2c_set_bus.
    while (!configured_) {
        Printer* printer = mcu_.printer();
        if (!printer || !mcu_.isSerialConnected())
            throw McuError("I2C bus not configured");
        co_await sleepUntil(printer->reactor(),
                            printer->reactor().monotonic() + .001);
    }

    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{
        pi(oid_), pb(write), pi(readLen)};
    if (i2cReadCmd_ && readLen > 0) {
        // New-style: i2c_read command/response.
        ResponseParams params =
            co_await i2cReadCmd_->send(args, minClock, reqClock, retry);
        co_return params;
    }
    if (i2cTransferCmd_ && !fileoutputWriteOnly_) {
        ResponseParams params =
            co_await i2cTransferCmd_->send(
                args, minClock, reqClock, retry);
        const std::string status = busStatus(params);
        if (status == "SUCCESS")
            co_return params;
        std::string err = "MCU '" + mcu_.name() + "' I2C request to addr " +
                          std::to_string(i2cAddress_) +
                          " reports error " + status;
        if (Printer* printer = mcu_.printer())
            printer->invokeShutdown(err);
        co_return params;
    }
    // fileoutput / write-only fallback: fire-and-forget, empty response.
    if (i2cWriteCmd_) {
        // New-style i2c_write command takes (oid, data) only.
        i2cWriteCmd_->send({pi(oid_), pb(write)}, minClock, reqClock);
    } else if (i2cWriteOnlyCmd_) {
        // Legacy i2c_transfer command takes (oid, write, read_len).
        i2cWriteOnlyCmd_->send({pi(oid_), pb(write), pi(readLen)},
                               minClock, reqClock);
    }
    ResponseParams params;
    co_return params;
}

// ---------------------------------------------------------------------------
// MCU_I2C_from_config (upstream bus.MCU_I2C_from_config)
// ---------------------------------------------------------------------------

std::shared_ptr<McuI2c> mcuI2cFromConfig(
    ConfigWrapper& config, std::optional<int> defaultAddr,
    int defaultSpeed, bool asyncWriteOnly)
{
    Printer* printer = config.getPrinter();
    if (!printer)
        throw ConfigError("i2c requires a printer");

    // i2c_mcu: upstream get_printer_mcu(printer, config.get('i2c_mcu','mcu'))
    const std::string mcuName =
        config.getOr("i2c_mcu", std::string("mcu")).value_or("mcu");
    auto mcuObj = printer->lookupObject(mcuName, nullptr);
    Mcu* i2cMcu = dynamic_cast<Mcu*>(mcuObj.get());
    if (!i2cMcu)
        throw ConfigError(config.getName() +
                          ": i2c_mcu did not produce an mcu object");

    const int speed = static_cast<int>(
        config.getIntOr("i2c_speed", defaultSpeed, 100000)
            .value_or(defaultSpeed));
    const int addr = static_cast<int>(
        config.getIntOr("i2c_address", defaultAddr, 0, 127)
            .value_or(defaultAddr.value_or(0)));

    auto ppinsObj = printer->lookupObject("pins", nullptr);
    auto* ppins = dynamic_cast<PrinterPins*>(ppinsObj.get());
    if (!ppins)
        throw PinError("pins object not available");

    std::optional<std::array<std::string, 2>> swPins;
    std::optional<std::string> bus;
    if (config.getOr("i2c_software_scl_pin", std::nullopt)
            .has_value()) {
        static const char* kSwNames[] = {"i2c_software_scl_pin",
                                         "i2c_software_sda_pin"};
        std::array<std::string, 2> names;
        for (int i = 0; i < 2; ++i) {
            PinParams swParams = ppins->lookupPin(
                config.get(kSwNames[i]), false, false, kSwNames[i]);
            if (swParams.chip != i2cMcu)
                throw PinError(config.getName() +
                               ": i2c pins must be on same mcu");
            names[i] = swParams.pin;
        }
        swPins = names;
        bus = std::nullopt;
    } else {
        bus = config.getOr("i2c_bus", std::nullopt);
    }
    return std::make_shared<McuI2c>(*i2cMcu, bus, addr, speed, swPins,
                                    asyncWriteOnly);
}

} // namespace tether::klipper::host
