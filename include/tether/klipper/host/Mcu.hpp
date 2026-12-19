#pragma once

/**
 * @file Mcu.hpp
 * @brief Master MCU object (KLIPPY-021), porting klippy/mcu.py: connection
 * management (MCUConnectHelper), restart handling (MCURestartHelper),
 * config command accumulation/finalization (MCUConfigHelper), statistics
 * (MCUStatsHelper), clock conversion wrappers, and IPinChip::setup_pin.
 *
 * The upstream helper classes are merged into Mcu as sections; behavior
 * and event wiring match upstream.
 */

#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/transport/IByteStreamTransport.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace tether::klipper::host {

class Printer;
class ConfigWrapper;

class Mcu : public PrinterObject, public IPinChip {
public:
    /**
     * @param config ConfigWrapper bound to this MCU's section ('mcu' or
     *        'mcu <name>').
     * @param clocksync Clock sync object (primary or secondary); the Mcu
     *        shares ownership so the sync outlives the object.
     * @param transportOverride Optional pre-built transport (tests /
     *        loopback). When null, the transport is derived from the
     *        'serial'/'baud'/'canbus_uuid' config options.
     */
    Mcu(ConfigWrapper& config, std::shared_ptr<McuClockSync> clocksync,
        std::shared_ptr<transport::IByteStreamTransport> transportOverride =
            nullptr);
    ~Mcu() override;

    // -- Identity -------------------------------------------------------------
    const std::string& name() const { return name_; }
    McuSerial& serial() { return *serial_; }
    const McuSerial& serial() const { return *serial_; }
    McuClockSync& clocksync() { return clocksync_; }
    Printer* printer() const { return printer_; }

    /// Upstream get_printer_mcu lookup helper equivalent is provided by
    /// Printer::lookupObject('mcu' / 'mcu <name>').

    // -- PrinterObject -----------------------------------------------------------
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;

    // -- IPinChip -----------------------------------------------------------------
    /// Upstream MCUConfigHelper.setup_pin: dispatch to typed pin objects.
    /// Pin object classes land with KLIPPY-024; unsupported types throw.
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

    // -- MCUConfigHelper API (used by pin objects and other modules) -------------
    bool isConfigFinalized() const { return configFinalized_; }
    /// True once the data dictionary is installed (identify handshake done).
    bool isSerialConnected() const
    {
        return serial_ && serial_->isConnected();
    }
    /// True once the klippy:connect get_config state machine completed
    /// (upstream _connect returns after the second config reply).
    bool isConfigDone() const { return configDone_; }
    void verifyNotFinalized() const;
    /// Upstream create_oid: returns the next OID (0-based).
    int createOid();
    void registerConfigCallback(std::function<void()> cb);
    /// Upstream add_config_cmd(cmd, is_init, on_restart).
    void addConfigCmd(const std::string& cmd, bool isInit = false,
                      bool onRestart = false);
    void registerPostInitCallback(std::function<void()> cb);
    void requestMoveQueueSlot() { ++reservedMoveSlots_; }
    /// Upstream get_query_slot(oid): returns an MCU clock time.
    int64_t getQuerySlot(int oid) const;
    /// Upstream seconds_to_clock.
    int64_t secondsToClock(double t) const;
    /// Upstream clock_to_print_time inverse alias used by pin objects.
    double clockToSeconds(int64_t clock) const { return clockToPrintTime(clock); }

    // -- Command helpers ------------------------------------------------------------
    /// Upstream lookup_command(msgformat[, cq]) -> CommandWrapper.
    McuCommand lookupCommand(
        const std::string& formatStr,
        std::optional<uint32_t> cmdQueue = std::nullopt);
    /// Upstream lookup_query_command(msgformat, respformat[, oid, cq,
    /// is_async]) -> CommandQueryWrapper.
    McuQueryCommand lookupQueryCommand(
        const std::string& cmdFormat, const std::string& respFormat,
        std::optional<uint8_t> oid = std::nullopt,
        std::optional<uint32_t> cmdQueue = std::nullopt,
        bool isAsync = false);
    /// Upstream try_lookup_command: nullopt when the format is unknown.
    std::optional<McuCommand> tryLookupCommand(
        const std::string& formatStr,
        std::optional<uint32_t> cmdQueue = std::nullopt) const;
    /// Upstream alloc_command_queue.
    McuSerial::CommandQueueId allocCommandQueue();
    /// Upstream register_serial_response -> AsyncResponseWrapper.
    std::shared_ptr<AsyncResponseHandle> registerSerialResponse(
        ResponseCallback cb, const std::string& msg,
        std::optional<uint8_t> oid = std::nullopt);
    /// Upstream check_valid_response.
    bool checkValidResponse(const std::string& formatStr) const;

    // -- Convenience one-shot helpers (thin wrappers over McuSerial) -----------
    /// Equivalent to lookup_command(format).send(params).
    void sendCommand(const std::string& formatStr,
                     const std::vector<protocol::ParamValue>& params = {});
    /// Equivalent to lookup_query_command(...).send() as a Completion.
    Completion<std::optional<ResponseParams>> queryCommand(
        const std::string& formatStr, const std::string& responseName,
        const std::vector<protocol::ParamValue>& params = {},
        int retries = 5);

    // -- ClockSync wrappers -----------------------------------------------------------
    int64_t printTimeToClock(double printTime) const;
    double clockToPrintTime(int64_t clock) const;
    double estimatedPrintTime(double eventtime) const;
    int64_t clock32ToClock64(uint32_t clock32) const;
    std::pair<double, double> calibrateClock(double printTime,
                                             double eventtime);
    /// Upstream MIN_SCHEDULE_TIME (seconds).
    double minScheduleTime() const { return 0.100; }
    /// Upstream MAX_NOMINAL_DURATION (seconds).
    double maxNominalDuration() const { return 3.0; }
    /// Upstream MAX_SCHEDULE_TICKS ((1<<31)-1 MCU clock ticks).
    static constexpr int64_t kMaxScheduleTicks = (int64_t{1} << 31) - 1;

    // -- MCUConnectHelper API ---------------------------------------------------------
    bool isShutdown() const { return isShutdown_; }
    const std::string& shutdownMsg() const { return shutdownMsg_; }
    bool isFileoutput() const;
    /// Upstream check_timeout(eventtime): invoke shutdown on lost comms.
    void checkTimeout(double eventtime);
    /// Upstream force_local_shutdown.
    void forceLocalShutdown();

    // -- MCURestartHelper API ---------------------------------------------------------
    /// Upstream _firmware_restart(force).
    void firmwareRestart(bool force = false);
    const std::string& restartMethod() const { return restartMethod_; }
    bool isMcuBridge() const { return isMcuBridge_; }

    // -- MCUStatsHelper API --------------------------------------------------------------
    /// Upstream get_status: mcu_version/build_versions/constants/kconfig.
    StatusMap statsInfo() const { return cloneStatusMap(statusInfo_); }

    // -- Connection (klippy:mcu_identify / MCUConnectHelper._attach) -------------
    /// Attach + identify + clocksync.connect + response registration.
    /// Equivalent to upstream _mcu_identify; invoked by the
    /// 'klippy:mcu_identify' event (call directly in tests).
    void connectMcu();
    /// Kick the get_config exchange (upstream MCUConfigHelper._connect).
    /// Idempotent: HostInstance calls this directly so the exchange
    /// finishes before module klippy:connect handlers run; the
    /// registered klippy:connect handler no-ops on the second call.
    void startConnectExchange() { onConnectEvent(); }

private:
    // Event handlers (registered in ctor).
    void onMcuIdentify();       // klippy:mcu_identify -> attach + identify
    void attachFile();          // debugoutput: connect_file path
    void onConnectEvent();      // klippy:connect -> config state machine
    void onShutdownEvent();     // klippy:shutdown -> emergency_stop
    void onFirmwareRestart();   // klippy:firmware_restart
    void onDisconnectEvent();   // klippy:disconnect
    void onReadyEvent();        // klippy:ready -> freq sanity check

    // Post-identify setup (dict installed).
    void onSerialConnected();
    /// CAN uuid verification reply (upstream connect_canbus check).
    void onCanbusIdResponse(const ResponseParams& p);
    /// Post-verify identify continuation.
    void finishSerialConnected();
    std::string logInfo() const;   // MCUConnectHelper.log_info
    void onAnalyzeShutdown();      // klippy:analyze_shutdown handler

    // klippy:connect config state machine.
    void connectQueryConfig();
    /// Upstream MCUConfigHelper._send_get_config — fileoutput returns a
    /// fixed dummy instead of a wire round trip.
    void sendGetConfig(ResponseCallback cb);
    void connectConfigReply1(const ResponseParams& params);
    void connectConfigReply2(const ResponseParams& params);
    void finalizeConfig();
    void sendConfigInitCommands(const std::vector<std::string>& cmds);

    // MCUStatsHelper.
    void handleStatsResponse(const ResponseParams& params);
    void handleShutdownResponse(const ResponseParams& params);
    void handleStartingResponse(const ResponseParams& params);

    // MCURestartHelper internals.
    void checkRestart(const std::string& reason);
    void checkRestartOnCrcMismatch();
    void checkRestartOnSendConfig();
    void checkRestartOnAttach();
    bool lookupAttachUartRts() const;
    void restartViaCommand();
    void restartArduino();
    void restartCheetah();
    void restartRpiUsb();

    Printer* printer_ = nullptr;
    std::string name_;
    std::string sectionName_;
    std::shared_ptr<McuClockSync> clocksyncOwner_;
    McuClockSync& clocksync_;
    std::unique_ptr<McuSerial> serial_;

    // MCUConfigHelper state.
    bool configFinalized_ = false;
    bool configDone_ = false;
    int oidCount_ = 0;
    int reservedMoveSlots_ = 0;
    std::vector<std::function<void()>> configCallbacks_;
    std::vector<std::function<void()>> postInitCallbacks_;
    std::vector<std::string> configCmds_;
    std::vector<std::string> restartCmds_;
    std::vector<std::string> initCmds_;
    uint32_t configCrc_ = 0;
    double mcuFreq_ = 0.;
    /// Guards onConnectEvent against duplicate exchanges when
    /// HostInstance pre-drives the exchange before klippy:connect.
    bool connectExchangeStarted_ = false;

    // MCUConnectHelper state.
    bool isShutdown_ = false;
    bool isTimeout_ = false;
    // True only when this MCU actually owns a FileTransport (debugoutput
    // without a transport override). isFileoutput() additionally reports
    // debugoutput mode for overridden transports used by tests.
    bool fileTransport_ = false;
    std::string shutdownMsg_;
    std::string serialport_;
    /// CAN bus UUID ([mcu] canbus_uuid) — empty on UART/pipe paths.
    std::string canbusUuid_;
    /// CAN interface name (canbus_interface option, default "can0").
    std::string canbusIface_ = "can0";
    /// CAN node id allocated by canbus_ids (0 on UART/pipe paths).
    int canbusNodeId_ = 0;
    int baud_ = 0;
    std::string emergencyStopCmd_;

    // MCURestartHelper state.
    std::string restartMethod_ = "command";
    std::string resetCmd_;
    std::string configResetCmd_;
    bool isMcuBridge_ = false;
    /// Guards the forced klippy:firmware_restart bridge handler against
    /// duplicate registration when the serial session re-identifies
    /// within the same Printer lifetime (upstream _mcu_identify runs
    /// once per Printer; master CAN/transport retries can re-run
    /// finishSerialConnected).
    bool bridgeRestartHandlerRegistered_ = false;

    // MCUStatsHelper state.
    StatusMap statusInfo_;
    double mcuTickAvg_ = 0., mcuTickStddev_ = 0., mcuTickAwake_ = 0.;
    double statsSumSqBase_ = 1.;
};

/// Optional per-MCU transport override used by tests/loopback harnesses.
/// Arguments are the config section name ('mcu', 'mcu aux') and the MCU
/// instance name ('mcu', 'aux'). A null return means "build the default
/// PipeTransport from config".
using McuTransportFactory = std::function<
    std::shared_ptr<transport::IByteStreamTransport>(
        const std::string& sectionName, const std::string& mcuName)>;

/// Upstream mcu.add_printer_objects: create 'mcu' + 'mcu *' objects with
/// shared primary clock sync. Intended as a phase-0 object provider.
void addPrinterObjectsMcu(ConfigWrapper& config,
                          McuTransportFactory transportFactory = {});

} // namespace tether::klipper::host
