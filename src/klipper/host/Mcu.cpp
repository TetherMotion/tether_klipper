/**
 * @file Mcu.cpp
 * @brief KLIPPY-021 — klippy/mcu.py port (MCU + merged helpers).
 */

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/MiscModules.hpp"
#include "tether/klipper/host/HubPowerControl.hpp"
#include "tether/klipper/host/McuAdc.hpp"
#include "tether/klipper/host/McuDigitalOut.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/McuPwm.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/SerialLineControl.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/utils/Crc.hpp"

#include "tether/klipper/transport/FileTransport.hpp"
#include "tether/klipper/transport/PipeTransport.hpp"
#ifdef TETHER_KLIPPER_CAN
#include "tether/klipper/transport/CanTransport.hpp"
#include "tether/hal/ICan.hpp"
#endif

#include <cerrno>
#include <chrono>
#include <cmath>
#include <exception>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <cstring>
#include <fcntl.h>
#include <format>
#include <thread>
#include <unistd.h>

namespace tether::klipper::host {

namespace {

constexpr const char* kRestartMethods[] = {"arduino", "cheetah", "command",
                                           "rpi_usb"};

std::string asString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    return {};
}

double asDouble(const StatusValue& v)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return 0.;
}

/// Python repr() for the optional kconfig string — upstream logs
/// `repr(msgparser.get_kconfig())` (None -> "None", str -> 'escaped').
std::string reprKconfig(const std::optional<std::string>& k)
{
    if (!k)
        return "None";
    std::string out = "'";
    for (const unsigned char c : *k) {
        switch (c) {
        case '\\': out += "\\\\"; break;
        case '\'': out += "\\'"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
            if (c < 0x20 || c == 0x7f) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\x%02x", c);
                out += buf;
            } else {
                out += static_cast<char>(c);
            }
        }
    }
    out += "'";
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// Construction / transport
// ---------------------------------------------------------------------------

Mcu::Mcu(ConfigWrapper& config, std::shared_ptr<McuClockSync> clocksync,
         std::shared_ptr<transport::IByteStreamTransport> transportOverride)
    : printer_(config.getPrinter())
    , clocksyncOwner_(std::move(clocksync))
    , clocksync_(*clocksyncOwner_)
{
    if (!printer_)
        throw ConfigError("Mcu requires a printer-bound ConfigWrapper");
    if (!clocksyncOwner_)
        throw ConfigError("Mcu requires a clock sync object");

    sectionName_ = config.getName();
    name_ = sectionName_;
    if (name_.rfind("mcu ", 0) == 0)
        name_ = name_.substr(4);

    // -- MCUConnectHelper config reads -------------------------------------
    // Upstream: canbus_uuid -> CAN path (loads canbus_ids/canbus_stats);
    // otherwise 'serial' is required and 'baud' only for UART paths.
    auto canbusUuid = config.getOr("canbus_uuid", std::nullopt);
    bool isPipePath = false;
    if (canbusUuid.has_value()) {
        // Upstream MCUConnectHelper: serialport = uuid, iface from
        // canbus_interface (default can0); canbus_ids allocates the
        // node id, canbus_stats <name> tracks bus health.
        canbusUuid_ = *canbusUuid;
        serialport_ = *canbusUuid;
        canbusIface_ = config.getOr("canbus_interface",
                                    std::string("can0")).value_or("can0");
        auto cbidObj = printer_->loadObject(config, "canbus_ids");
        auto* cbid = dynamic_cast<PrinterCANBus*>(cbidObj.get());
        if (!cbid)
            throw ConfigError("canbus_ids object not available");
        canbusNodeId_ = cbid->addUuid(config, *canbusUuid, canbusIface_);
        printer_->loadObject(config, "canbus_stats " + name_,
                             std::shared_ptr<PrinterObject>{});
    } else {
        serialport_ = config.get("serial");
        isPipePath =
            serialport_.rfind("/dev/rpmsg_", 0) == 0 ||
            serialport_.rfind("/tmp/klipper_host_", 0) == 0;
        if (!isPipePath)
            baud_ = static_cast<int>(
                config.getIntOr("baud", 250000, 2400, std::nullopt)
                    .value_or(0));
    }

    // -- MCURestartHelper config reads --------------------------------------
    // restart_methods = [None, 'arduino', 'cheetah', 'command', 'rpi_usb']
    // '' models upstream None.
    if (baud_ != 0) {
        auto raw = config.getOr("restart_method", std::nullopt);
        if (raw.has_value()) {
            bool valid = false;
            for (const char* m : kRestartMethods)
                if (*raw == m)
                    valid = true;
            if (!valid)
                throw ConfigError("Choice '" + *raw +
                                  "' for option 'restart_method' in section '" +
                                  sectionName_ + "' is not a valid choice");
            restartMethod_ = *raw;
        } else {
            restartMethod_.clear(); // upstream None
        }
    } else {
        restartMethod_ = "command";
    }

    // -- Transport ------------------------------------------------------------
    // Upstream connect_uart/connect_pipe run inside connect() with retry;
    // PipeTransport.open() performs the actual open, so construction is
    // side-effect free.
    std::shared_ptr<transport::IByteStreamTransport> transport;
    // Upstream _attach_file: debugoutput mode routes blocks to a per-MCU
    // output file ('mcu' -> debugoutput, others -> debugoutput-<name>).
    const bool fileoutput =
        printer_->startArgs().debugoutput.has_value() &&
        !transportOverride;
    if (fileoutput) {
        const std::string& dout = *printer_->startArgs().debugoutput;
        transport = std::make_shared<transport::FileTransport>(
            name_ == "mcu" ? dout : dout + "-" + name_);
        fileTransport_ = true;
    } else if (transportOverride) {
        transport = std::move(transportOverride);
    }
#ifdef TETHER_KLIPPER_CAN
    else if (!canbusUuid_.empty()) {
        // Upstream serialhdl.connect_canbus data plane: the byte stream
        // is tunneled over CAN frames. Host->MCU uses txid = nodeid*2+256,
        // MCU->host txid+1; the SET_NODEID admin frame (0x3f0) goes out
        // once the bus opens, before the 'c' session starts.
        transport::CanTransportConfig cc;
        cc.canConfig.interfaceName = canbusIface_;
        // vcan has no physical bus: frames only reach other local sockets
        // when the sender's CAN_RAW_LOOPBACK is enabled. Own frames are
        // still suppressed via receiveOwn=false and filtered by rxCanId.
        cc.canConfig.loopback = true;
        cc.txCanId = static_cast<uint32_t>(canbusNodeId_) * 2 + 256;
        cc.rxCanId = cc.txCanId + 1;
        // SET_NODEID: <0x01><uuid 6B MSB-first><nodeid>
        uint64_t uuid = 0;
        std::string hex = canbusUuid_;
        if (hex.rfind("0x", 0) == 0 || hex.rfind("0X", 0) == 0)
            hex = hex.substr(2);
        for (char c : hex)
            uuid = uuid * 16 +
                   static_cast<uint64_t>(c <= '9' ? c - '0'
                                                  : (c | 32) - 'a' + 10);
        hal::CanFrame admin{};
        admin.id = 0x3f0;
        admin.dlc = 8;
        admin.data[0] = 0x01;
        for (int i = 0; i < 6; ++i)
            admin.data[1 + i] =
                static_cast<uint8_t>((uuid >> (40 - i * 8)) & 0xff);
        admin.data[7] = static_cast<uint8_t>(canbusNodeId_);
        cc.adminTxFrames.push_back(admin);
        transport = std::make_shared<transport::CanTransport>(std::move(cc));
    }
#endif
    else {
        if (!canbusUuid_.empty())
            throw ConfigError(
                "MCU '" + name_ + "' uses canbus_uuid but this build "
                "has no CAN transport (TETHER_KLIPPER_CAN=OFF)");
        transport::PipeTransportConfig pc;
        pc.devicePath = serialport_;
        if (isPipePath) {
            pc.noTermios = true;
        } else {
            pc.baudRate = static_cast<uint32_t>(baud_);
            // Upstream connect_uart passes lookup_attach_uart_rts() to the
            // serial handle: RTS deasserted for 'cheetah' so the stateful
            // bootloader is not triggered on attach.
            pc.deassertRts = !lookupAttachUartRts();
        }
        transport = std::make_shared<transport::PipeTransport>(pc);
    }

    serial_ = std::make_unique<McuSerial>(printer_->reactor(), transport,
                                          name_);
    serial_->setOnConnect([this] { onSerialConnected(); });
    serial_->setOnDisconnect([this] {
        isShutdown_ = true;
    });

    // -- MCUConfigHelper ctor: register chip with 'pins' ----------------------
    auto pinsObj = printer_->lookupObject("pins", nullptr);
    auto* pins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (!pins)
        throw ConfigError("MCU '" + name_ +
                          "' requires the 'pins' object to be loaded first");
    pins->registerChip(name_, this);

    // -- Event handlers ---------------------------------------------------------
    printer_->registerEventHandler("klippy:mcu_identify",
                                   [this](const EventArgs&) {
                                       onMcuIdentify();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("klippy:connect",
                                   [this](const EventArgs&) {
                                       onConnectEvent();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("klippy:shutdown",
                                   [this](const EventArgs&) {
                                       onShutdownEvent();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("klippy:firmware_restart",
                                   [this](const EventArgs&) {
                                       onFirmwareRestart();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("klippy:disconnect",
                                   [this](const EventArgs&) {
                                       onDisconnectEvent();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("klippy:ready",
                                   [this](const EventArgs&) {
                                       onReadyEvent();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("klippy:analyze_shutdown",
                                   [this](const EventArgs&) {
                                       onAnalyzeShutdown();
                                       return StatusValue{};
                                   });
}

Mcu::~Mcu() { serial_->disconnect(); }

// ---------------------------------------------------------------------------
// Connection / identify
// ---------------------------------------------------------------------------

void Mcu::connectMcu() { onMcuIdentify(); }

void Mcu::onMcuIdentify()
{
    if (fileTransport_) {
        // Upstream _mcu_identify -> _attach_file: skips
        // check_restart_on_attach (that lives in _attach).
        attachFile();
        return;
    }
    // MCURestartHelper.check_restart_on_attach (rpi_usb power probe).
    checkRestartOnAttach();
    if (!canbusUuid_.empty()) {
        // Upstream _attach CAN path: node id comes from canbus_ids,
        // then serial.connect_canbus(uuid, nodeid, iface).
        auto cbidObj = printer_->lookupObject("canbus_ids", nullptr);
        auto* cbid = dynamic_cast<PrinterCANBus*>(cbidObj.get());
        if (!cbid)
            throw McuError("canbus_ids object not available");
        const int nodeid = cbid->getNodeId(canbusUuid_);
        serial_->connectCanbus(canbusUuid_, nodeid, canbusIface_);
        return;
    }
    serial_->connect();
}

void Mcu::attachFile()
{
    // Upstream MCUConnectHelper._attach_file: per-MCU output file plus
    // the matching dictionary ('dictionary' for 'mcu',
    // 'dictionary_<name>' otherwise), fed to serial.connect_file.
    const StartArgs& args = printer_->startArgs();
    const std::string dictKey =
        name_ == "mcu" ? "dictionary" : "dictionary_" + name_;
    const std::string& dictPath = args[dictKey];
    if (dictPath.empty())
        throw McuError("MCU '" + name_ +
                       "' fileoutput mode requires start_args '" +
                       dictKey + "'");
    std::ifstream dfile(dictPath, std::ios::binary);
    if (!dfile)
        throw McuError("MCU '" + name_ +
                       "' unable to open data dictionary '" + dictPath +
                       "'");
    const std::string dictData((std::istreambuf_iterator<char>(dfile)),
                               std::istreambuf_iterator<char>());
    serial_->connectFileOutput(dictData);
}

void Mcu::onDisconnectEvent() { serial_->disconnect(); }

void Mcu::onSerialConnected()
{
    // Upstream connect_canbus verifies the canbus_uuid<->nodeid mapping
    // via get_canbus_id right after the session starts; on mismatch (or
    // a missing/failed response) it disconnects and retries the whole
    // attach. Dictionaries without the command (non-CAN firmware)
    // skip the check.
    if (!canbusUuid_.empty() &&
        serial_->dict().lookupCommand("get_canbus_id")) {
        serial_->sendWithResponseCb(
            "get_canbus_id", "canbus_id",
            [this](const ResponseParams& p) {
                onCanbusIdResponse(p);
            });
        return;
    }
    finishSerialConnected();
}

void Mcu::onCanbusIdResponse(const ResponseParams& p)
{
    // Expected value: the 6-byte big-endian CAN UUID (upstream compares
    // bytearray(params['canbus_uuid']) against the SET_NODEID payload).
    std::string want(6, '\0');
    {
        std::string hex = canbusUuid_;
        if (hex.rfind("0x", 0) == 0 || hex.rfind("0X", 0) == 0)
            hex = hex.substr(2);
        uint64_t uuid = 0;
        for (char c : hex)
            uuid = uuid * 16 +
                   static_cast<uint64_t>(c <= '9' ? c - '0'
                                                  : (c | 32) - 'a' + 10);
        for (int i = 0; i < 6; ++i)
            want[static_cast<size_t>(i)] =
                static_cast<char>((uuid >> (40 - i * 8)) & 0xff);
    }
    bool match = false;
    auto it = p.items.find("canbus_uuid");
    if (it != p.items.end()) {
        if (const auto* s = std::get_if<std::string>(&it->second.data))
            match = *s == want;
        else if (const auto* l =
                     std::get_if<std::unique_ptr<StatusList>>(
                         &it->second.data)) {
            if ((*l)->items.size() == want.size()) {
                match = true;
                for (size_t i = 0; i < want.size(); ++i) {
                    const auto* v =
                        std::get_if<int64_t>(&(*l)->items[i].data);
                    if (!v || *v !=
                                   static_cast<uint8_t>(want[i])) {
                        match = false;
                        break;
                    }
                }
            }
        }
    }
    if (match) {
        finishSerialConnected();
        return;
    }
    // Upstream: logging.info("Failed to match canbus_uuid - retrying..")
    // then disconnect() and the connect_canbus loop runs again.
    printer_->log("mcu '" + name_ +
                  "': Failed to match canbus_uuid - retrying..");
    serial_->disconnect();
    serial_->connectCanbus(canbusUuid_, canbusNodeId_, canbusIface_);
}

void Mcu::finishSerialConnected()
{
    // MCUStatsHelper._mcu_identify (runs after attach; upstream order:
    // conn_helper._mcu_identify -> clocksync.connect -> restart_helper
    // ._mcu_identify -> stats_helper._mcu_identify -> config_helper
    // ._mcu_identify; all post-dict work is merged here in that order).
    mcuFreq_ = serial_->getConstantFloat("CLOCK_FREQ");
    statsSumSqBase_ = serial_->getConstantFloat("STATS_SUMSQ_BASE");

    // Clock sync connect — upstream uses clocksync.connect_file in
    // debugoutput mode (fixed clock estimate, no get_clock queries).
    // Gated on fileTransport_ (not isFileoutput()) so tests overriding
    // the transport still run the real handshake.
    if (fileTransport_)
        clocksync_.connectFile(*serial_);
    else
        clocksync_.connect(*serial_);

    // MCURestartHelper._mcu_identify.
    if (serial_->dict().lookupCommand("reset"))
        resetCmd_ = "reset";
    if (serial_->dict().lookupCommand("config_reset"))
        configResetCmd_ = "config_reset";
    const bool extOnly = resetCmd_.empty() && configResetCmd_.empty();
    if (restartMethod_.empty()) {
        const bool hasSerialBaud =
            serial_->constants().count("SERIAL_BAUD") != 0;
        if (!hasSerialBaud && !extOnly)
            restartMethod_ = "command";
    }
    if (serial_->constants().count("CANBUS_BRIDGE")) {
        isMcuBridge_ = true;
        // Upstream registers _firmware_restart_bridge inside
        // MCURestartHelper._mcu_identify, which fires once per Printer
        // lifetime. master can re-run finishSerialConnected on a serial
        // re-identify (CAN uuid retry, transport reconnect), so guard
        // against stacking forced-restart handlers.
        if (!bridgeRestartHandlerRegistered_) {
            bridgeRestartHandlerRegistered_ = true;
            printer_->registerEventHandler(
                "klippy:firmware_restart",
                [this](const EventArgs&) {
                    firmwareRestart(true);
                    return StatusValue{};
                });
        }
    }

    // MCUConnectHelper._mcu_identify: emergency stop + responses.
    if (!serial_->dict().lookupCommand("emergency_stop"))
        throw McuError("MCU '" + name_ +
                       "' dictionary lacks 'emergency_stop' command");
    emergencyStopCmd_ = "emergency_stop";
    serial_->registerResponse(
        [this](const ResponseParams& p) { handleShutdownResponse(p); },
        "shutdown");
    serial_->registerResponse(
        [this](const ResponseParams& p) { handleShutdownResponse(p); },
        "is_shutdown");
    serial_->registerResponse(
        [this](const ResponseParams& p) { handleStartingResponse(p); },
        "starting");
    serial_->registerResponse(
        [this](const ResponseParams& p) { handleStatsResponse(p); },
        "stats");

    // Status info (MCUStatsHelper._mcu_identify).
    StatusMap constants;
    for (const auto& [k, v] : serial_->constants()) {
        constants.items[k] = std::visit(
            [](const auto& x) -> StatusValue {
                using T = std::decay_t<decltype(x)>;
                if constexpr (std::is_same_v<T, int64_t>)
                    return statusInt(x);
                else
                    return statusString(x);
            },
            v);
    }
    statusInfo_.items["mcu_version"] =
        statusString(serial_->version());
    statusInfo_.items["mcu_build_versions"] =
        statusString(serial_->buildVersions());
    statusInfo_.items["mcu_constants"] = statusObject(std::move(constants));
    // Upstream mcu_kconfig = msgparser.get_kconfig() — string or None.
    if (serial_->kconfig())
        statusInfo_.items["mcu_kconfig"] = statusString(*serial_->kconfig());
    else
        statusInfo_.items["mcu_kconfig"] = statusNull();

    // MCUConfigHelper._mcu_identify: pin reservations + schedule check.
    auto pinsObj = printer_->lookupObject("pins", nullptr);
    auto* pins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (pins) {
        auto& resolver = pins->getPinResolver(name_);
        for (const auto& [cname, value] : serial_->constants()) {
            if (cname.rfind("RESERVE_PINS_", 0) != 0)
                continue;
            const auto* s = std::get_if<std::string>(&value);
            if (!s)
                continue;
            // Upstream value.split(',') — elements are not stripped.
            size_t pos = 0;
            while (pos <= s->size()) {
                size_t comma = s->find(',', pos);
                std::string pin = s->substr(
                    pos, comma == std::string::npos
                             ? std::string::npos : comma - pos);
                if (!pin.empty())
                    resolver.reservePin(pin, cname.substr(13));
                if (comma == std::string::npos)
                    break;
                pos = comma + 1;
            }
        }
    }
    if (maxNominalDuration() * mcuFreq_ > 0x7fffffff)
        throw McuError(
            "Too high clock speed for MCU '" + name_ +
            "' to be able to resolve a maximum nominal duration of " +
            std::to_string(maxNominalDuration()) + "s");

    // Upstream logging.info(conn_helper.log_info()).
    printer_->log(logInfo());
}

std::string Mcu::logInfo() const
{
    // MCUConnectHelper.log_info().
    std::string constants;
    for (const auto& [k, v] : serial_->constants()) {
        if (!constants.empty())
            constants += ' ';
        constants += k + "=";
        if (const auto* s = std::get_if<std::string>(&v))
            constants += *s;
        else if (const auto* i = std::get_if<int64_t>(&v))
            constants += std::to_string(*i);
    }
    return "Loaded MCU '" + name_ + "' " +
           std::to_string(serial_->dict().messages().size()) +
           " commands (" + serial_->version() + " / " +
           serial_->buildVersions() + ")\n" +
           "MCU '" + name_ + "' config: " + constants + "\n" +
           "MCU '" + name_ + "' kconfig: " + reprKconfig(serial_->kconfig());
}

// ---------------------------------------------------------------------------
// klippy:connect — MCUConfigHelper._connect state machine
// ---------------------------------------------------------------------------

void Mcu::onConnectEvent()
{
    // HostInstance drives the config exchange directly so it completes
    // before module klippy:connect handlers run (upstream ordering:
    // mcu._connect is synchronous).  The registered klippy:connect
    // handler re-fires afterwards — guard against a duplicate exchange.
    if (connectExchangeStarted_)
        return;
    connectExchangeStarted_ = true;
    connectQueryConfig();
}

void Mcu::connectQueryConfig()
{
    // The reply callbacks run inside the serial pump (outside _connect's
    // try block upstream), so route failures through the shared connect
    // error mapping instead of the reactor error handler.
    sendGetConfig(
        [this](const ResponseParams& p) {
            try {
                connectConfigReply1(p);
            } catch (...) {
                reportConnectFailure(*printer_,
                                     std::current_exception());
            }
        });
}

void Mcu::sendGetConfig(ResponseCallback cb)
{
    if (fileTransport_) {
        // Upstream MCUConfigHelper._send_get_config fileoutput branch:
        // returns a fixed dummy — no wire round trip, get_config is never
        // written to the debugoutput file.
        ResponseParams p;
        p.items["is_config"] = statusInt(0);
        p.items["move_count"] = statusInt(500);
        p.items["crc"] = statusInt(0);
        cb(p);
        return;
    }
    serial_->sendWithResponseCb("get_config", "config", std::move(cb),
                                {}, 5);
}

void Mcu::connectConfigReply1(const ResponseParams& params)
{
    if (params.items.empty()) {
        throw McuError("MCU '" + name_ +
                       "' error during config: " + shutdownMsg_);
    }
    auto get = [&](const char* k) -> double {
        auto it = params.items.find(k);
        return it == params.items.end() ? 0. : asDouble(it->second);
    };
    const bool isConfig = get("is_config") != 0.;
    const uint32_t crc = static_cast<uint32_t>(get("crc"));
    const bool isShutdown = get("is_shutdown") != 0.;
    // Upstream checks conn_helper.is_shutdown() first, then the response
    // parameter.
    if (isShutdown_)
        throw McuError("MCU '" + name_ + "' error during config: " +
                       shutdownMsg_);
    if (isShutdown)
        throw McuError("Can not update MCU '" + name_ +
                       "' config as it is shutdown");

    std::vector<std::string> cfgInitCmds;
    if (!isConfig) {
        // Not configured - full config required.
        checkRestartOnSendConfig();
        finalizeConfig();
        cfgInitCmds = configCmds_;
        cfgInitCmds.insert(cfgInitCmds.end(), initCmds_.begin(),
                           initCmds_.end());
    } else {
        if (printer_->startArgs().startReason == "firmware_restart")
            throw McuError("Failed automated reset of MCU '" + name_ + "'");
        finalizeConfig();
        if (configCrc_ != crc) {
            checkRestartOnCrcMismatch();
            throw McuError("MCU '" + name_ +
                           "' CRC does not match config");
        }
        cfgInitCmds = restartCmds_;
        cfgInitCmds.insert(cfgInitCmds.end(), initCmds_.begin(),
                           initCmds_.end());
    }
    sendConfigInitCommands(cfgInitCmds);

    // Second get_config to confirm.
    sendGetConfig(
        [this](const ResponseParams& p) {
            try {
                connectConfigReply2(p);
            } catch (...) {
                reportConnectFailure(*printer_,
                                     std::current_exception());
            }
        });
}

void Mcu::sendConfigInitCommands(const std::vector<std::string>& cmds)
{
    // Upstream _send_cfg_init_commands: enumeration errors on 'pin' values
    // surface as config errors naming the offending pin.
    for (const auto& c : cmds) {
        try {
            serial_->sendCommandLine(c);
        } catch (const EnumerationError& e) {
            if (e.enumName() == "pin") {
                throw ConfigError("Pin '" + e.value() +
                                  "' is not a valid pin name on mcu '" +
                                  name_ + "'");
            }
            throw;
        }
    }
}

void Mcu::connectConfigReply2(const ResponseParams& params)
{
    if (params.items.empty())
        throw McuError("Unable to configure MCU '" + name_ + "'");
    auto get = [&](const char* k) -> double {
        auto it = params.items.find(k);
        return it == params.items.end() ? 0. : asDouble(it->second);
    };
    const bool isConfig = get("is_config") != 0.;
    if (!isConfig && !isFileoutput())
        throw McuError("Unable to configure MCU '" + name_ + "'");

    // Post-init callbacks.
    for (auto& cb : postInitCallbacks_)
        cb();

    const int moveCount = static_cast<int>(get("move_count"));
    if (moveCount < reservedMoveSlots_)
        throw McuError("Too few moves available on MCU '" + name_ + "'");
    const int ssMoveCount = moveCount - reservedMoveSlots_;

    // motion_queuing.setup_mcu_movequeue (upstream MCUConfigHelper._connect).
    // The object exists once any stepper/toolhead loaded it; skip when the
    // printer has no motion stack yet (e.g. bare-MCU tests).
    auto mqObj = printer_->lookupObject("motion_queuing", nullptr);
    if (auto* mq =
            dynamic_cast<motion::MotionQueuing*>(mqObj.get()))
        mq->setupMcuMovequeue(*this, serial_.get(), ssMoveCount);

    // Log config information (upstream log_info + rollover info).
    std::string logInfo = "Loaded MCU '" + name_ + "'";
    const std::string moveMsg =
        "Configured MCU '" + name_ + "' (" + std::to_string(moveCount) +
        " moves)";
    printer_->setRolloverInfo(name_, logInfo + "\n" + moveMsg, false);
    configDone_ = true;
}

void Mcu::finalizeConfig()
{
    if (configFinalized_)
        throw McuError("Internal error! MCU already configured");

    for (auto& cb : configCallbacks_)
        cb();
    configFinalized_ = true;

    // allocate_oids goes first.
    configCmds_.insert(configCmds_.begin(),
                       "allocate_oids count=" + std::to_string(oidCount_));

    // Resolve pin names through the chip's PinResolver.
    auto pinsObj = printer_->lookupObject("pins", nullptr);
    auto* pins = dynamic_cast<PrinterPins*>(pinsObj.get());
    if (pins) {
        auto& resolver = pins->getPinResolver(name_);
        for (auto* list : {&configCmds_, &restartCmds_, &initCmds_}) {
            for (auto& cmd : *list)
                cmd = resolver.updateCommand(cmd);
        }
    }

    // Config CRC over the joined commands (zlib crc32, masked to u32).
    std::string encoded;
    for (size_t i = 0; i < configCmds_.size(); ++i) {
        if (i)
            encoded += '\n';
        encoded += configCmds_[i];
    }
    configCrc_ = EtherCAT::Utils::crc32(
        reinterpret_cast<const uint8_t*>(encoded.data()),
        encoded.size()) & 0xffffffffu;
    configCmds_.push_back("finalize_config crc=" +
                          std::to_string(configCrc_));
}

// ---------------------------------------------------------------------------
// MCUConfigHelper API
// ---------------------------------------------------------------------------

void Mcu::verifyNotFinalized() const
{
    if (configFinalized_)
        throw McuError("Internal error! MCU already configured");
}

int Mcu::createOid()
{
    verifyNotFinalized();
    return oidCount_++;
}

void Mcu::registerConfigCallback(std::function<void()> cb)
{
    verifyNotFinalized();
    configCallbacks_.push_back(std::move(cb));
}

void Mcu::addConfigCmd(const std::string& cmd, bool isInit, bool onRestart)
{
    verifyNotFinalized();
    if (isInit)
        initCmds_.push_back(cmd);
    else if (onRestart)
        restartCmds_.push_back(cmd);
    else
        configCmds_.push_back(cmd);
}

void Mcu::registerPostInitCallback(std::function<void()> cb)
{
    verifyNotFinalized();
    postInitCallbacks_.push_back(std::move(cb));
}

int64_t Mcu::getQuerySlot(int oid) const
{
    const int64_t slot = secondsToClock(oid * 0.01);
    const int64_t t = static_cast<int64_t>(
                          estimatedPrintTime(printer_->reactor().monotonic())) +
                      1.5;
    return printTimeToClock(static_cast<double>(t)) + slot;
}

int64_t Mcu::secondsToClock(double t) const
{
    return static_cast<int64_t>(t * mcuFreq_);
}

// ---------------------------------------------------------------------------
// Command helpers
// ---------------------------------------------------------------------------

void Mcu::sendCommand(const std::string& formatStr,
                      const std::vector<protocol::ParamValue>& params)
{
    serial_->send(formatStr, params);
}

Completion<std::optional<ResponseParams>> Mcu::queryCommand(
    const std::string& formatStr, const std::string& responseName,
    const std::vector<protocol::ParamValue>& params, int retries)
{
    return serial_->sendWithResponse(formatStr, responseName, params,
                                     retries);
}

McuCommand Mcu::lookupCommand(const std::string& formatStr,
                              std::optional<uint32_t> cmdQueue)
{
    return McuCommand(*serial_, formatStr,
                      cmdQueue.value_or(serial_->defaultCommandQueue()));
}

McuQueryCommand Mcu::lookupQueryCommand(
    const std::string& cmdFormat, const std::string& respFormat,
    std::optional<uint8_t> oid, std::optional<uint32_t> cmdQueue,
    bool isAsync)
{
    return McuQueryCommand(*serial_, *this, cmdFormat, respFormat, oid,
                           cmdQueue.value_or(serial_->defaultCommandQueue()),
                           isAsync);
}

std::optional<McuCommand> Mcu::tryLookupCommand(
    const std::string& formatStr, std::optional<uint32_t> cmdQueue) const
{
    // Upstream lookup_command raises msgproto.error for unknown/invalid
    // formats; try_lookup_command swallows it -> None.
    if (!serial_->dict().lookupCommand(formatStr))
        return std::nullopt;
    return McuCommand(*serial_, formatStr,
                      cmdQueue.value_or(serial_->defaultCommandQueue()));
}

McuSerial::CommandQueueId Mcu::allocCommandQueue()
{
    return serial_->allocCommandQueue();
}

std::shared_ptr<AsyncResponseHandle> Mcu::registerSerialResponse(
    ResponseCallback cb, const std::string& msg,
    std::optional<uint8_t> oid)
{
    return std::make_shared<AsyncResponseHandle>(*serial_, *this,
                                                 std::move(cb), msg, oid);
}

bool Mcu::checkValidResponse(const std::string& formatStr) const
{
    // Upstream check_valid_response looks up the *command* table.
    return serial_->dict().lookupCommand(formatStr).has_value();
}

// ---------------------------------------------------------------------------
// ClockSync wrappers
// ---------------------------------------------------------------------------

int64_t Mcu::printTimeToClock(double printTime) const
{
    return clocksync_.printTimeToClock(printTime);
}

double Mcu::clockToPrintTime(int64_t clock) const
{
    return clocksync_.clockToPrintTime(clock);
}

double Mcu::estimatedPrintTime(double eventtime) const
{
    // Upstream MCU.__init__ replaces estimated_print_time with a dummy
    // returning 0 when in fileoutput debug mode.
    if (isFileoutput())
        return 0.;
    return clocksync_.estimatedPrintTime(eventtime);
}

int64_t Mcu::clock32ToClock64(uint32_t clock32) const
{
    return clocksync_.clock32ToClock64(clock32);
}

std::pair<double, double> Mcu::calibrateClock(double printTime,
                                             double eventtime)
{
    auto result = clocksync_.calibrateClock(printTime, eventtime);
    checkTimeout(eventtime);
    return result;
}

// ---------------------------------------------------------------------------
// MCUConnectHelper API
// ---------------------------------------------------------------------------

bool Mcu::isFileoutput() const
{
    return printer_->startArgs().debugoutput.has_value();
}

void Mcu::checkTimeout(double eventtime)
{
    if (clocksync_.isActive() || isFileoutput() || isTimeout_)
        return;
    isTimeout_ = true;
    printer_->invokeShutdown("Lost communication with MCU '" + name_ + "'");
    (void)eventtime;
}

void Mcu::forceLocalShutdown()
{
    isShutdown_ = true;
    if (!emergencyStopCmd_.empty())
        serial_->send(emergencyStopCmd_);
}

void Mcu::onShutdownEvent()
{
    // MCUConnectHelper._shutdown: send emergency_stop unless already
    // shutdown (upstream force=False path).
    if (emergencyStopCmd_.empty() || isShutdown_)
        return;
    serial_->send(emergencyStopCmd_);
}

void Mcu::onAnalyzeShutdown()
{
    // MCUConnectHelper._analyze_shutdown.
    if (isFileoutput())
        return;
    printer_->log("MCU '" + name_ + "' shutdown: " + shutdownMsg_ + "\n" +
                  clocksync_.dumpDebug() + "\n" + serial_->dumpDebug());
}

void Mcu::handleShutdownResponse(const ResponseParams& params)
{
    if (isShutdown_)
        return;
    isShutdown_ = true;
    auto it = params.items.find("static_string_id");
    shutdownMsg_ = it != params.items.end() ? asString(it->second) : "";
    std::string eventType;
    auto nit = params.items.find("#name");
    if (nit != params.items.end())
        eventType = asString(nit->second);
    StatusValue shutdownClock;
    auto cit = params.items.find("clock");
    if (cit != params.items.end())
        shutdownClock =
            statusInt(clock32ToClock64(
                static_cast<uint32_t>(asDouble(cit->second))));
    StatusMap details;
    details.items["reason"] = statusString(shutdownMsg_);
    details.items["mcu"] = statusString(name_);
    details.items["event_type"] = statusString(eventType);
    details.items["shutdown_clock"] = std::move(shutdownClock);
    EventArgs args;
    args.push_back(statusObject(std::move(details)));
    printer_->invokeAsyncShutdown("MCU shutdown", std::move(args));
}

void Mcu::handleStartingResponse(const ResponseParams&)
{
    if (!isShutdown_) {
        printer_->invokeAsyncShutdown(
            "MCU '" + name_ + "' spontaneous restart");
    }
}

void Mcu::handleStatsResponse(const ResponseParams& params)
{
    auto get = [&](const char* k) -> double {
        auto it = params.items.find(k);
        return it == params.items.end() ? 0. : asDouble(it->second);
    };
    const double count = get("count");
    const double tickSum = get("sum");
    if (count > 0 && mcuFreq_ > 0) {
        const double c = 1.0 / (count * mcuFreq_);
        mcuTickAvg_ = tickSum * c;
        const double tickSumSq = get("sumsq") * statsSumSqBase_;
        const double diff = count * tickSumSq - tickSum * tickSum;
        mcuTickStddev_ = c * std::sqrt(std::max(0., diff));
        mcuTickAwake_ = tickSum / mcuFreq_;
    }
}

// ---------------------------------------------------------------------------
// MCUStatsHelper
// ---------------------------------------------------------------------------

StatusMap Mcu::getStatus(double) { return cloneStatusMap(statusInfo_); }

std::pair<bool, std::string> Mcu::stats(double)
{
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "mcu_awake=%.03f mcu_task_avg=%.06f mcu_task_stddev=%.06f",
                  mcuTickAwake_, mcuTickAvg_, mcuTickStddev_);
    std::string stats = std::string(buf) + " " + serial_->stats() + " " +
                        clocksync_.stats();
    // Parse "k=v k=v" into last_stats (float when '.' present, else int).
    StatusMap lastStats;
    size_t pos = 0;
    while (pos < stats.size()) {
        while (pos < stats.size() && stats[pos] == ' ')
            ++pos;
        size_t eq = stats.find('=', pos);
        if (eq == std::string::npos)
            break;
        size_t end = stats.find(' ', eq);
        std::string key = stats.substr(pos, eq - pos);
        std::string val = stats.substr(eq + 1,
                                       end == std::string::npos
                                           ? std::string::npos
                                           : end - eq - 1);
        if (val.find('.') != std::string::npos)
            lastStats.items[key] = statusDouble(std::stod(val));
        else
            lastStats.items[key] = statusInt(std::stoll(val));
        pos = (end == std::string::npos) ? stats.size() : end;
    }
    statusInfo_.items["last_stats"] = statusObject(std::move(lastStats));
    return {false, name_ + ": " + stats};
}

void Mcu::onReadyEvent()
{
    // Upstream _ready: MCU freq sanity check -> runtime_warning.
    if (isFileoutput() || mcuFreq_ <= 0)
        return;
    const double now = printer_->reactor().monotonic();
    const double calcFreq =
        clocksync_.getClock(now + 1.) - clocksync_.getClock(now);
    const double freqDiff = std::abs(mcuFreq_ - calcFreq);
    const int mcuFreqMhz = static_cast<int>(mcuFreq_ / 1000000. + 0.5);
    const int calcFreqMhz = static_cast<int>(calcFreq / 1000000. + 0.5);
    if (freqDiff > mcuFreq_ * 0.01 && mcuFreqMhz != calcFreqMhz) {
        auto pconfig = printer_->configObject();
        if (pconfig) {
            pconfig->runtimeWarning(
                "MCU '" + name_ + "' configured for " +
                std::to_string(mcuFreqMhz) + "Mhz but running at " +
                std::to_string(calcFreqMhz) + "Mhz!");
        }
    }
}

// ---------------------------------------------------------------------------
// MCURestartHelper
// ---------------------------------------------------------------------------

void Mcu::checkRestart(const std::string& reason)
{
    if (printer_->startArgs().startReason == "firmware_restart")
        return;
    printer_->log("Attempting automated MCU '" + name_ +
                  "' restart: " + reason);
    printer_->requestExit("firmware_restart");
    // Upstream pauses 2s for the device to reboot before erroring; the
    // reactor pause is a test-only primitive, so we proceed directly.
    throw McuError("Attempt MCU '" + name_ + "' restart failed");
}

void Mcu::checkRestartOnCrcMismatch()
{
    checkRestart("CRC mismatch");
}

void Mcu::checkRestartOnSendConfig()
{
    if (restartMethod_ == "rpi_usb")
        checkRestart("full reset before config");
}

void Mcu::checkRestartOnAttach()
{
    // rpi_usb: serial port may not exist until USB power is applied.
    if (restartMethod_ == "rpi_usb") {
        // Probe existence.
        if (::access(serialport_.c_str(), F_OK) != 0)
            checkRestart("enable power");
    }
}

bool Mcu::lookupAttachUartRts() const
{
    // Cheetah boards require RTS deasserted to avoid the bootloader.
    return restartMethod_ != "cheetah";
}

void Mcu::restartViaCommand()
{
    if ((resetCmd_.empty() && configResetCmd_.empty()) ||
        !clocksync_.isActive()) {
        printer_->log("Unable to issue reset command on MCU '" + name_ +
                      "'");
        return;
    }
    if (resetCmd_.empty()) {
        printer_->log("Attempting MCU '" + name_ + "' config_reset command");
        forceLocalShutdown();
        // Upstream reactor.pause(+0.015) between shutdown and send, and
        // again before disconnect (master runs synchronously: sleep_for).
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        serial_->sendCommandLine(configResetCmd_);
    } else {
        printer_->log("Attempting MCU '" + name_ + "' reset command");
        serial_->sendCommandLine(resetCmd_);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    serial_->disconnect();
}

void Mcu::restartArduino()
{
    printer_->log("Attempting MCU '" + name_ + "' reset");
    serial_->disconnect();
    // Upstream serialhdl.arduino_reset: DTR toggle at 2400 baud on a
    // transient handle. Non-UART transports have no device path and skip.
    if (auto* devPath = serial_->serialDevicePath()) {
        if (!SerialLineControl::arduinoReset(*devPath))
            printer_->log("Unable to open serial port '" + *devPath +
                          "' for MCU '" + name_ + "' reset");
    }
}

void Mcu::restartCheetah()
{
    printer_->log("Attempting MCU '" + name_ + "' Cheetah-style reset");
    serial_->disconnect();
    // Upstream serialhdl.cheetah_reset: RTS/DTR dance at 2400 baud.
    if (auto* devPath = serial_->serialDevicePath()) {
        if (!SerialLineControl::cheetahReset(*devPath))
            printer_->log("Unable to open serial port '" + *devPath +
                          "' for MCU '" + name_ + "' reset");
    }
}

void Mcu::restartRpiUsb()
{
    printer_->log("Attempting MCU '" + name_ + "' reset via rpi usb power");
    serial_->disconnect();
    // Upstream chelper.run_hub_ctrl(0/1): power-cycle hub port 2. Upstream
    // reactor.pause(2s) yields cooperatively; master runs this synchronously
    // so the delay is a blocking sleep — the wall-clock timing is identical
    // and the reactor is already tearing down for the restart.
    if (!setUsbHubPortPower(false))
        printer_->log("Unable to disable USB hub port power for MCU '" +
                      name_ + "'");
    std::this_thread::sleep_for(std::chrono::seconds(2));
    if (!setUsbHubPortPower(true))
        printer_->log("Unable to enable USB hub port power for MCU '" +
                      name_ + "'");
}

void Mcu::firmwareRestart(bool force)
{
    if (isMcuBridge_ && !force)
        return;
    if (restartMethod_ == "rpi_usb")
        restartRpiUsb();
    else if (restartMethod_ == "command")
        restartViaCommand();
    else if (restartMethod_ == "cheetah")
        restartCheetah();
    else
        restartArduino();
}

void Mcu::onFirmwareRestart() { firmwareRestart(false); }

// ---------------------------------------------------------------------------
// IPinChip
// ---------------------------------------------------------------------------

std::shared_ptr<PrinterObject> Mcu::setupPin(
    const std::string& pinType, const PinParams& params)
{
    verifyNotFinalized();
    // Upstream MCUConfigHelper.setup_pin dispatch (mcu.py): pin objects
    // for endstop/digital_out/pwm/adc. KLIPPY-024 delivers endstop;
    // digital_out/pwm/adc land with their own tickets.
    if (pinType == "endstop")
        return std::make_shared<McuEndstop>(*this, params);
    if (pinType == "digital_out")
        return std::make_shared<MCUDigitalOut>(*this, params);
    if (pinType == "pwm")
        return std::make_shared<MCUPwm>(*this, params);
    if (pinType == "adc")
        return std::make_shared<MCUAdc>(*this, params);
    throw PinError("pin type " + pinType + " not supported on mcu");
}

// ---------------------------------------------------------------------------
// add_printer_objects equivalent
// ---------------------------------------------------------------------------

void addPrinterObjectsMcu(ConfigWrapper& config,
                          McuTransportFactory transportFactory)
{
    Printer* printer = config.getPrinter();
    if (!printer)
        return;
    Reactor& reactor = printer->reactor();

    // Upstream mcu.add_printer_objects: one shared primary ClockSync,
    // 'mcu' object always created (missing section -> config error on
    // 'serial', matching upstream), 'mcu <name>' -> SecondarySync.
    auto mainsync = std::make_shared<McuClockSync>(reactor);

    auto makeTransport = [&](const std::string& section,
                             const std::string& mcuName) {
        if (!transportFactory)
            return std::shared_ptr<transport::IByteStreamTransport>{};
        return transportFactory(section, mcuName);
    };

    ConfigWrapper mcuConfig = config.getSection("mcu");
    printer->addObject(
        "mcu",
        std::make_shared<Mcu>(mcuConfig, mainsync,
                              makeTransport("mcu", "mcu")));

    for (auto& sec : config.getPrefixSections("mcu ")) {
        auto secondary =
            std::make_shared<SecondaryMcuClockSync>(reactor, *mainsync);
        const std::string section = sec.getName();
        const std::string mcuName =
            section.rfind("mcu ", 0) == 0 ? section.substr(4) : section;
        printer->addObject(
            section,
            std::make_shared<Mcu>(sec, secondary,
                                  makeTransport(section, mcuName)));
    }
}

} // namespace tether::klipper::host
