#pragma once

/**
 * @file Palette2.hpp
 * @brief Host2 '[palette2]' module (KLIPPY-064) — port of
 * klippy/extras/palette2.py (pinned Klipper commit ce7002b, Palette 2
 * firmware 9.0.9+ Omega protocol).
 *
 * Serial I/O goes through tether::klippy::transport::IByteStreamTransport
 * (default: PosixSerialByteStream over /dev/tty*); tests may inject any
 * transport via setSerialTransportFactory().  The upstream pyserial
 * blocking reads become non-blocking drains inside reactor timers, and
 * the reactor.pause()-based _wait_for_heartbeat becomes a coroutine —
 * upstream's in-callback pause is not expressible (and would deadlock)
 * on the host2 reactor, which runs gcode handlers and timers on one
 * thread.
 */

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/transport/IByteStreamTransport.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;
class PauseResume;
class Printer;
class ToolHead;
class VirtualSdcard;

class Palette2 : public PrinterObject {
public:
    explicit Palette2(ConfigWrapper& config);
    ~Palette2() override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream serial.Serial(port, baud, timeout=0) factory.  Tests
    /// inject loopback/pipe transports here.
    using SerialTransportFactory =
        std::function<std::unique_ptr<transport::IByteStreamTransport>(
            const std::string& port, uint32_t baud)>;
    void setSerialTransportFactory(SerialTransportFactory factory)
    {
        transportFactory_ = std::move(factory);
    }

    // -- G-code commands ---------------------------------------------------
    void cmdConnect(GcodeCommand& gcmd);            // PALETTE_CONNECT
    void cmdDisconnect(GcodeCommand& gcmd);
    void cmdClear(GcodeCommand& gcmd);              // PALETTE_CLEAR
    void cmdCut(GcodeCommand& gcmd);                // PALETTE_CUT
    void cmdSmartLoad(GcodeCommand& gcmd);          // PALETTE_SMART_LOAD
    void cmdOmegaDefault(GcodeCommand& gcmd);       // O-codes w/o handler

    // Omega g-code handlers (upstream cmd_O*).
    void cmdO1(GcodeCommand& gcmd);
    void cmdO9(GcodeCommand& gcmd);
    void cmdO21(GcodeCommand& gcmd);
    void cmdO22(GcodeCommand& gcmd);
    void cmdO23(GcodeCommand& gcmd);
    void cmdO24(GcodeCommand& gcmd);
    void cmdO25(GcodeCommand& gcmd);
    void cmdO26(GcodeCommand& gcmd);
    void cmdO27(GcodeCommand& gcmd);
    void cmdO28(GcodeCommand& gcmd);
    void cmdO29(GcodeCommand& gcmd);
    void cmdO31(GcodeCommand& gcmd);
    void cmdO32(GcodeCommand& gcmd);

    // -- Test/introspection hooks -------------------------------------------
    bool isConnected() const { return serial_ != nullptr; }
    bool isPrinting() const { return isPrinting_; }
    bool isLoading() const { return isLoading_; }
    bool isSplicing() const { return isSplicing_; }
    std::optional<int64_t> remainingLoadLength() const
    {
        return remainingLoadLength_;
    }
    const std::vector<std::string>& files() const { return files_; }
    /// Feed one device->host line through the same path _run_Read uses.
    void injectDeviceLineForTesting(const std::string& line);

private:
    // -- Upstream private helpers -------------------------------------------
    void reset();
    bool checkP2(GcodeCommand* gcmd);
    /// Upstream _wait_for_heartbeat as a coroutine; returns false on the
    /// SETUP_TIMEOUT path (caller reports the command error).
    Task<bool> waitForHeartbeat();
    Task<void> connectSetupWait();
    Task<void> o1SetupWait(const std::string& commandLine);
    /// Upstream reactor command_error path for async continuations.
    void respondCommandError(const std::string& msg);

    // -- Device->host Omega dispatch (upstream p2cmd*) ----------------------
    void p2cmd(const std::string& line);
    void p2cmdO20(const std::vector<std::string>& params);
    void p2cmdO34(const std::vector<std::string>& params);
    void p2cmdO40(const std::vector<std::string>& params);
    void p2cmdO50(const std::vector<std::string>& params);
    void p2cmdO53(const std::vector<std::string>& params);
    void p2cmdO88(const std::vector<std::string>& params);
    void p2cmdO97(const std::vector<std::string>& params);
    void p2cmdO100(const std::vector<std::string>& params);
    void p2cmdO102(const std::vector<std::string>& params);
    /// Upstream _param_Matcher.
    bool paramMatcher(
        const std::vector<std::tuple<std::function<void(const std::vector<std::string>&)>,
                                    size_t, std::vector<std::string>>>&
            matchers,
        const std::vector<std::string>& params);

    // -- Reactor timers ------------------------------------------------------
    double runRead(double eventtime);
    double runWrite(double eventtime);
    double runHeartbeat(double eventtime);
    double runSmartLoad(double eventtime);

    void enqueueWrite(const std::string& line);
    void disconnect();

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PauseResume* pauseResume_ = nullptr;
    VirtualSdcard* virtualSdcard_ = nullptr;
    ToolHead* toolhead_ = nullptr;
    std::shared_ptr<PrinterObject> gcodeMoveObj_;

    SerialTransportFactory transportFactory_;
    std::unique_ptr<transport::IByteStreamTransport> serial_;
    std::string serialPort_;
    uint32_t baud_ = 115200;
    double feedrateSplice_ = 0.8;
    double feedrateNormal_ = 1.0;
    int64_t autoLoadSpeed_ = 2;
    std::optional<double> autoCancelVariation_;

    // Upstream _reset() state.
    std::vector<std::string> files_;
    bool isSetupComplete_ = false;
    bool isSplicing_ = false;
    bool isLoading_ = false;
    std::optional<int64_t> remainingLoadLength_;
    std::vector<std::string> omegaAlgorithms_;
    size_t omegaAlgorithmsCounter_ = 0;
    std::vector<std::pair<int, std::string>> omegaSplices_;
    size_t omegaSplicesCounter_ = 0;
    struct OmegaPing {
        int64_t number = 0;
        double percent = 0.;
    };
    std::vector<OmegaPing> omegaPings_;
    std::vector<OmegaPing> omegaPongs_;
    std::optional<std::string> omegaCurrentPing_;
    /// Upstream omega_header: 9 slots, None until O21..O29 arrive.
    std::array<std::optional<std::string>, 9> omegaHeader_{};
    size_t omegaHeaderCounter_ = 0;
    std::string omegaLastCommand_;
    std::vector<std::string> omegaDrives_;

    // I/O state.
    TimerHandle readTimer_;
    TimerHandle writeTimer_;
    TimerHandle heartbeatTimer_;
    TimerHandle smartLoadTimer_;
    std::string readBuffer_;
    std::deque<std::string> readQueue_;
    std::deque<std::string> writeQueue_;
    std::optional<double> heartbeat_;
    bool signalDisconnect_ = false;
    bool isPrinting_ = false;
};

/// Register the '[palette2]' module (upstream palette2.load_config).
void registerPalette2Module(ModuleRegistry& registry);

} // namespace tether::klipper::host
