// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file Palette2.cpp
 * @brief '[palette2]' module — port of klippy/extras/palette2.py
 * (KLIPPY-064, pinned Klipper commit ce7002b). See Palette2.hpp for the
 * transport and coroutine adaptations.
 */

#include "tether/klipper/host/Palette2.hpp"

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <format>
#include <span>
#include <stdexcept>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/PauseResume.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"
#include "tether/klipper/transport/PosixSerialByteStream.hpp"

namespace tether::klipper::host {

namespace {

// Upstream palette2.py constants.
constexpr const char* kHeartbeat = "O99";
constexpr const char* kCut = "O10 D5";
constexpr const char* kClearCommands[] = {
    "O10 D5", "O10 D0 D0 D0 DFFE1", "O10 D1 D0 D0 DFFE1",
    "O10 D2 D0 D0 DFFE1", "O10 D3 D0 D0 DFFE1",
    "O10 D4 D0 D0 D0069"};
constexpr const char* kFilename = "O51";
constexpr const char* kFilenamesDone = "O52";
constexpr const char* kFirmware = "O50";
constexpr const char* kPing = "O31";
constexpr const char* kSmartLoadStop = "O102 D1";
constexpr const char* kNotConnected =
    "Palette 2 is not connected, connect first";

constexpr double kHeartbeatSend = 5.;
constexpr double kHeartbeatTimeout = (kHeartbeatSend * 2.) + 1.;
constexpr double kSetupTimeout = 10.;
constexpr double kSerialTimer = 0.1;
constexpr double kAutoloadTimer = 5.;

/// Coroutine sleep until an absolute reactor monotonic time.
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

/// Fire-and-forget gcode.run_script (upstream run_script call sites).
Task<void> runScript(GcodeDispatch* gcode, std::string script)
{
    co_await gcode->runScript(script);
}

void spawnScript(GcodeDispatch* gcode, const std::string& script)
{
    auto task = runScript(gcode, script);
    task.detach();
}

std::string trim(const std::string& s)
{
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos)
        return "";
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

std::vector<std::string> splitWs(const std::string& s)
{
    std::vector<std::string> out;
    size_t i = 0;
    while (i < s.size()) {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t'))
            ++i;
        size_t j = i;
        while (j < s.size() && s[j] != ' ' && s[j] != '\t')
            ++j;
        if (j > i)
            out.push_back(s.substr(i, j - i));
        i = j;
    }
    return out;
}

bool startsWithDOrU(const std::string& s)
{
    return !s.empty() && (s[0] == 'D' || s[0] == 'U');
}

} // namespace

// ---------------------------------------------------------------------------
// Construction / registration
// ---------------------------------------------------------------------------

Palette2::Palette2(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    reactor_ = &printer_->reactor();

    // Upstream wraps load_object failures in printer.config_error with a
    // module-specific message.
    try
    {
        auto vsObj = printer_->loadObject(config, "virtual_sdcard");
        virtualSdcard_ = dynamic_cast<VirtualSdcard*>(vsObj.get());
        if (!virtualSdcard_)
            throw ConfigError("bad virtual_sdcard object");
    }
    catch (const ConfigError&)
    {
        throw ConfigError(
            "Palette 2 requires [virtual_sdcard] to work,"
            " please add it to your config!");
    }
    try
    {
        auto prObj = printer_->loadObject(config, "pause_resume");
        pauseResume_ = dynamic_cast<PauseResume*>(prObj.get());
        if (!pauseResume_)
            throw ConfigError("bad pause_resume object");
    }
    catch (const ConfigError&)
    {
        throw ConfigError(
            "Palette 2 requires [pause_resume] to work,"
            " please add it to your config!");
    }
    gcodeMoveObj_ = printer_->loadObject(config, "gcode_move");

    gcode_ = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode_)
        throw ConfigError("palette2 requires the 'gcode' object");

    // Upstream registers the palette g-code commands.
    gcode_->registerCommand("PALETTE_CONNECT",
                            [this](GcodeCommand& g) { cmdConnect(g); },
                            false, "Connect to the Palette 2");
    gcode_->registerCommand("PALETTE_DISCONNECT",
                            [this](GcodeCommand& g) { cmdDisconnect(g); },
                            false, "Disconnect from the Palette 2");
    gcode_->registerCommand("PALETTE_CLEAR",
                            [this](GcodeCommand& g) { cmdClear(g); },
                            false, "Clear the input and output of the "
                                   "Palette 2");
    gcode_->registerCommand("PALETTE_CUT",
                            [this](GcodeCommand& g) { cmdCut(g); },
                            false, "Cut the outgoing filament");
    gcode_->registerCommand("PALETTE_SMART_LOAD",
                            [this](GcodeCommand& g) { cmdSmartLoad(g); },
                            false,
                            "Automatically load filament through the "
                            "extruder");

    serialPort_ = config.get("serial");
    if (serialPort_.empty())
        throw ConfigError("Invalid serial port specific for Palette 2");
    baud_ = static_cast<uint32_t>(
        config.getIntOr("baud", 115200).value_or(115200));
    feedrateSplice_ = config.getFloatOr("feedrate_splice", 0.8, 0., 1.)
                          .value_or(0.8);
    feedrateNormal_ = config.getFloatOr("feedrate_normal", 1.0, 0., 1.)
                          .value_or(1.0);
    autoLoadSpeed_ = config.getIntOr("auto_load_speed", 2).value_or(2);
    autoCancelVariation_ =
        config.getFloatOr("auto_cancel_variation", std::nullopt, 0.01,
                          0.2);

    // Omega code matchers: O0..O32; implemented handlers where upstream
    // defines cmd_O<n>, cmd_OmegaDefault otherwise.
    struct OmegaCmd {
        const char* name;
        void (Palette2::*fn)(GcodeCommand&);
    };
    static const OmegaCmd kOmegaCmds[] = {
        {"O1", &Palette2::cmdO1},   {"O9", &Palette2::cmdO9},
        {"O21", &Palette2::cmdO21}, {"O22", &Palette2::cmdO22},
        {"O23", &Palette2::cmdO23}, {"O24", &Palette2::cmdO24},
        {"O25", &Palette2::cmdO25}, {"O26", &Palette2::cmdO26},
        {"O27", &Palette2::cmdO27}, {"O28", &Palette2::cmdO28},
        {"O29", &Palette2::cmdO29}, {"O31", &Palette2::cmdO31},
        {"O32", &Palette2::cmdO32},
    };
    for (int i = 0; i <= 32; ++i)
    {
        const std::string name = "O" + std::to_string(i);
        void (Palette2::*fn)(GcodeCommand&) = &Palette2::cmdOmegaDefault;
        for (const auto& oc : kOmegaCmds)
            if (name == oc.name)
                fn = oc.fn;
        gcode_->registerCommand(
            name, [this, fn](GcodeCommand& g) { (this->*fn)(g); }, false,
            std::nullopt);
    }

    reset();

    // Default transport factory: real POSIX serial (upstream pyserial).
    transportFactory_ =
        [](const std::string& port, uint32_t baud)
        -> std::unique_ptr<transport::IByteStreamTransport> {
        return std::make_unique<transport::PosixSerialByteStream>(
            port, baud);
    };
}

Palette2::~Palette2()
{
    if (serial_)
        serial_->close();
}

void Palette2::reset()
{
    files_.clear();
    isSetupComplete_ = false;
    isSplicing_ = false;
    isLoading_ = false;
    remainingLoadLength_.reset();
    omegaAlgorithms_.clear();
    omegaAlgorithmsCounter_ = 0;
    omegaSplices_.clear();
    omegaSplicesCounter_ = 0;
    omegaPings_.clear();
    omegaPongs_.clear();
    omegaCurrentPing_.reset();
    for (auto& h : omegaHeader_)
        h.reset();
    omegaHeaderCounter_ = 0;
    omegaLastCommand_.clear();
    omegaDrives_.clear();
}

// ---------------------------------------------------------------------------
// G-code commands
// ---------------------------------------------------------------------------

bool Palette2::checkP2(GcodeCommand* gcmd)
{
    if (serial_)
        return true;
    if (gcmd)
        gcmd->responder()->respondInfo(kNotConnected);
    return false;
}

void Palette2::cmdConnect(GcodeCommand& gcmd)
{
    if (serial_)
    {
        gcmd.responder()->respondInfo(
            "Palette 2 serial port is already active, disconnect first");
        return;
    }

    signalDisconnect_ = false;
    printer_->log(std::format("Connecting to Palette 2 on port ({}) at ({})",
                              serialPort_, baud_));
    try
    {
        serial_ = transportFactory_(serialPort_, baud_);
        if (!serial_ || !serial_->open())
        {
            serial_.reset();
            gcmd.responder()->respondInfo(
                "Unable to connect to the Palette 2");
            return;
        }
    }
    catch (...)
    {
        serial_.reset();
        gcmd.responder()->respondInfo("Unable to connect to the Palette 2");
        return;
    }

    readBuffer_.clear();
    readQueue_.clear();
    writeQueue_.clear();

    readTimer_ = reactor_->registerTimer(
        [this](double et) { return runRead(et); }, Reactor::NOW);
    writeTimer_ = reactor_->registerTimer(
        [this](double et) { return runWrite(et); }, Reactor::NOW);
    heartbeatTimer_ = reactor_->registerTimer(
        [this](double et) { return runHeartbeat(et); }, Reactor::NOW);

    // Tell the device we're alive, then wait (async) for its heartbeat.
    enqueueWrite("\n");
    enqueueWrite(kFirmware);
    auto task = connectSetupWait();
    task.detach();
}

void Palette2::cmdDisconnect(GcodeCommand& /*gcmd*/)
{
    // Upstream cmd_Disconnect body — also invoked internally by the read /
    // heartbeat timers, which always emit the message.
    disconnect();
}

void Palette2::disconnect()
{
    gcode_->respondInfo("Disconnecting from Palette 2");
    if (serial_)
    {
        serial_->close();
        serial_.reset();
    }
    if (readTimer_)
        reactor_->unregisterTimer(readTimer_);
    if (writeTimer_)
        reactor_->unregisterTimer(writeTimer_);
    if (heartbeatTimer_)
        reactor_->unregisterTimer(heartbeatTimer_);
    readTimer_.reset();
    writeTimer_.reset();
    heartbeatTimer_.reset();
    heartbeat_.reset();
    isPrinting_ = false;
}

void Palette2::cmdClear(GcodeCommand& gcmd)
{
    printer_->log("Clearing Palette 2 input and output");
    if (checkP2(&gcmd))
        for (const char* l : kClearCommands)
            enqueueWrite(l);
}

void Palette2::cmdCut(GcodeCommand& gcmd)
{
    printer_->log("Cutting outgoing filament in Palette 2");
    if (checkP2(&gcmd))
        enqueueWrite(kCut);
}

void Palette2::cmdSmartLoad(GcodeCommand& gcmd)
{
    if (checkP2(&gcmd))
    {
        if (!isLoading_)
        {
            gcmd.responder()->respondInfo(
                "Cannot auto load when the Palette 2 is not ready");
            return;
        }
        p2cmdO102({});
    }
}

void Palette2::cmdOmegaDefault(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega Code: {}", gcmd.command()));
    if (checkP2(&gcmd))
        enqueueWrite(gcmd.commandLine());
}

// ---------------------------------------------------------------------------
// Heartbeat wait (upstream _wait_for_heartbeat as a coroutine)
// ---------------------------------------------------------------------------

Task<bool> Palette2::waitForHeartbeat()
{
    const double startTs = reactor_->monotonic();
    double currTs = startTs;
    // Upstream: while heartbeat is None or (stale and still inside the
    // setup window): pause(currTs + 1).  The coroutine polls on the same
    // 1s cadence without blocking the reactor.
    for (;;)
    {
        const bool have = heartbeat_.has_value();
        const bool stale =
            have && *heartbeat_ < (currTs - kSetupTimeout);
        const bool withinWindow = startTs > (currTs - kSetupTimeout);
        if (have && !(stale && withinWindow))
            break;
        co_await sleepUntil(*reactor_, currTs + 1.);
        currTs = reactor_->monotonic();
    }
    if (!heartbeat_.has_value() ||
        *heartbeat_ < (currTs - kSetupTimeout))
        co_return false;
    co_return true;
}

void Palette2::respondCommandError(const std::string& msg)
{
    // Mirrors GcodeDispatch's CommandError path (respondError is private;
    // reproduce its observable output: log + "!! <first line>" + event).
    printer_->log(msg);
    const std::string stripped = trim(msg);
    const size_t nl = stripped.find('\n');
    gcode_->respondRaw(
        "!! " + (nl == std::string::npos ? stripped
                                         : stripped.substr(0, nl)));
    printer_->sendEvent("gcode:command_error");
}

Task<void> Palette2::connectSetupWait()
{
    if (!co_await waitForHeartbeat())
    {
        signalDisconnect_ = true;
        respondCommandError("No response from Palette 2");
    }
}

Task<void> Palette2::o1SetupWait(const std::string& commandLine)
{
    if (!co_await waitForHeartbeat())
    {
        signalDisconnect_ = true;
        respondCommandError("No response from Palette 2");
        co_return;
    }
    enqueueWrite(commandLine);
    gcode_->respondInfo("Palette 2 waiting on user to complete setup");
    if (pauseResume_)
        pauseResume_->sendPauseCommand();
}

// ---------------------------------------------------------------------------
// Omega g-code handlers (upstream cmd_O*)
// ---------------------------------------------------------------------------

void Palette2::cmdO1(GcodeCommand& gcmd)
{
    printer_->log("Initializing print with Palette 2");
    if (!serial_)
        throw CommandError(
            "Cannot initialize print, palette 2 is not connected");
    if (heartbeatTimer_)
        reactor_->updateTimer(heartbeatTimer_, Reactor::NOW);
    auto task = o1SetupWait(gcmd.commandLine());
    task.detach();
}

void Palette2::cmdO9(GcodeCommand& gcmd)
{
    printer_->log("Print finished, resetting Palette 2 state");
    if (checkP2(&gcmd))
        enqueueWrite(gcmd.commandLine());
    isPrinting_ = false;
}

void Palette2::cmdO21(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega version: {}", gcmd.commandLine()));
    reset();
    omegaHeader_[0] = gcmd.commandLine();
    isPrinting_ = true;
}

void Palette2::cmdO22(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega printer profile: {}",
                              gcmd.commandLine()));
    omegaHeader_[1] = gcmd.commandLine();
}

void Palette2::cmdO23(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega slicer profile: {}",
                              gcmd.commandLine()));
    omegaHeader_[2] = gcmd.commandLine();
}

void Palette2::cmdO24(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega PPM: {}", gcmd.commandLine()));
    omegaHeader_[3] = gcmd.commandLine();
}

void Palette2::cmdO25(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega inputs: {}", gcmd.commandLine()));
    omegaHeader_[4] = gcmd.commandLine();
    // drives = omega_header[4][4:].split() — substr skips "O25 " prefix.
    std::vector<std::string> drives;
    if (omegaHeader_[4])
    {
        const std::string& h = *omegaHeader_[4];
        drives = splitWs(h.size() > 4 ? h.substr(4) : "");
    }
    for (size_t idx = 0; idx < drives.size(); ++idx)
    {
        std::string state = drives[idx].substr(0, 2);
        if (state == "D1")
            drives[idx] = "U" + std::to_string(60 + idx);
    }
    omegaDrives_.clear();
    for (const auto& d : drives)
        if (d != "D0")
            omegaDrives_.push_back(d);
    printer_->log(std::format("Omega drives: {}", omegaDrives_.empty()
                              ? std::string()
                              : [&] {
                                    std::string s;
                                    for (const auto& d : omegaDrives_)
                                        s += d + " ";
                                    return s;
                                }()));
}

void Palette2::cmdO26(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega splices {}", gcmd.commandLine()));
    omegaHeader_[5] = gcmd.commandLine();
}

void Palette2::cmdO27(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega pings: {}", gcmd.commandLine()));
    omegaHeader_[6] = gcmd.commandLine();
}

void Palette2::cmdO28(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega MSF NA: {}", gcmd.commandLine()));
    omegaHeader_[7] = gcmd.commandLine();
}

void Palette2::cmdO29(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega MSF NH: {}", gcmd.commandLine()));
    omegaHeader_[8] = gcmd.commandLine();
}

void Palette2::cmdO31(GcodeCommand& gcmd)
{
    if (checkP2(&gcmd))
    {
        omegaCurrentPing_ = gcmd.commandLine();
        printer_->log(std::format("Omega ping command: {}",
                                  gcmd.commandLine()));
        enqueueWrite(kPing);
        // Upstream creates a G4 P10 command object (no-op side effect).
        ParamMap dwellParams;
        dwellParams.set("P", "10");
        gcode_->createGcodeCommand("G4", "G4", dwellParams);
    }
}

void Palette2::cmdO32(GcodeCommand& gcmd)
{
    printer_->log(std::format("Omega algorithm: {}",
                              gcmd.commandLine()));
    omegaAlgorithms_.push_back(gcmd.commandLine());
}

// ---------------------------------------------------------------------------
// Device->host Omega dispatch (upstream p2cmd*)
// ---------------------------------------------------------------------------

void Palette2::p2cmd(const std::string& line)
{
    const auto tokens = splitWs(line);
    if (tokens.empty())
        return;
    const std::string& ocode = tokens[0];
    std::vector<std::string> params(tokens.begin() + 1, tokens.end());
    // Upstream validates params start with D/U but the check is a no-op
    // (`all()` over non-empty strings is always true); dispatch directly.

    if (ocode == "O20")
        p2cmdO20(params);
    else if (ocode == "O34")
        p2cmdO34(params);
    else if (ocode == "O40")
        p2cmdO40(params);
    else if (ocode == "O50")
        p2cmdO50(params);
    else if (ocode == "O53")
        p2cmdO53(params);
    else if (ocode == "O88")
        p2cmdO88(params);
    else if (ocode == "O97")
        p2cmdO97(params);
    else if (ocode == "O100")
        p2cmdO100(params);
    else if (ocode == "O102")
        p2cmdO102(params);
}

void Palette2::p2cmdO20(const std::vector<std::string>& params)
{
    if (!isPrinting_)
        return;
    if (params.empty())
        return;
    // First print, we can ignore
    if (params[0] == "D5")
    {
        printer_->log("First print on Palette");
        return;
    }
    int n = 0;
    try
    {
        n = std::stoi(params[0].substr(1));
    }
    catch (...)
    {
        printer_->log("O20 command has invalid parameters");
        return;
    }
    if (n == 0)
    {
        if (omegaHeaderCounter_ >= omegaHeader_.size())
            return;
        printer_->log(std::format("Sending omega header {}",
                                  omegaHeaderCounter_));
        if (omegaHeader_[omegaHeaderCounter_])
            enqueueWrite(*omegaHeader_[omegaHeaderCounter_]);
        ++omegaHeaderCounter_;
    }
    else if (n == 1)
    {
        if (omegaSplicesCounter_ >= omegaSplices_.size())
            return;
        printer_->log(std::format("Sending splice info {}",
                                  omegaSplicesCounter_));
        const auto& splice = omegaSplices_[omegaSplicesCounter_];
        enqueueWrite(std::format("O30 D{} D{}", splice.first,
                                 splice.second));
        ++omegaSplicesCounter_;
    }
    else if (n == 2)
    {
        printer_->log(std::format("Sending current ping info {}",
                                  omegaCurrentPing_.value_or("")));
        if (omegaCurrentPing_)
            enqueueWrite(*omegaCurrentPing_);
    }
    else if (n == 4)
    {
        if (omegaAlgorithmsCounter_ >= omegaAlgorithms_.size())
            return;
        printer_->log(std::format("Sending algorithm info {}",
                                  omegaAlgorithmsCounter_));
        enqueueWrite(omegaAlgorithms_[omegaAlgorithmsCounter_]);
        ++omegaAlgorithmsCounter_;
    }
    else if (n == 8)
    {
        printer_->log("Resending the last command to Palette 2");
        enqueueWrite(omegaLastCommand_);
    }
}

void Palette2::p2cmdO34(const std::vector<std::string>& params)
{
    if (!isPrinting_)
        return;
    auto checkPingVariation = [this](double lastPing) {
        if (autoCancelVariation_.has_value())
        {
            const double pingMax =
                100. + (*autoCancelVariation_ * 100.);
            const double pingMin =
                100. - (*autoCancelVariation_ * 100.);
            if (lastPing < pingMin || lastPing > pingMax)
            {
                printer_->log("Ping variation is too high, "
                              "cancelling print");
                spawnScript(gcode_, "CANCEL_PRINT");
            }
        }
    };
    if (params.size() > 2)
    {
        double percent = 0.;
        try
        {
            percent = std::stod(params[1].substr(1));
        }
        catch (...)
        {
            return;
        }
        if (params[0] == "D1")
        {
            OmegaPing d{static_cast<int64_t>(omegaPings_.size()) + 1,
                        percent};
            printer_->log(std::format("Ping {}, {} percent",
                                      d.number, percent));
            omegaPings_.push_back(d);
            checkPingVariation(percent);
        }
        else if (params[0] == "D2")
        {
            OmegaPing d{static_cast<int64_t>(omegaPongs_.size()) + 1,
                        percent};
            printer_->log(std::format("Pong {}, {} percent",
                                      d.number, percent));
            omegaPongs_.push_back(d);
        }
    }
}

void Palette2::p2cmdO40(const std::vector<std::string>& /*params*/)
{
    printer_->log("Resume request from Palette 2");
    if (pauseResume_)
        pauseResume_->sendResumeCommand();
}

void Palette2::p2cmdO50(const std::vector<std::string>& params)
{
    if (params.size() > 1)
    {
        const std::string fw =
            params[0].size() > 1 ? params[0].substr(1) : "";
        printer_->log(std::format(
            "Palette 2 firmware version {} detected", fw));
        // Upstream compares strings lexicographically.
        if (fw < "9.0.9")
        {
            printer_->log(
                "Palette 2 firmware version is too old, "
                "update to at least 9.0.9");
            return;
        }
    }
    else
    {
        files_.clear();
        for (const auto& [file, size] : virtualSdcard_->fileList(true))
            if (file.find(".mcf.gcode") != std::string::npos)
                files_.push_back(file);
        for (const auto& file : files_)
            enqueueWrite(std::format("{} D{}", kFilename, file));
        enqueueWrite(kFilenamesDone);
    }
}

void Palette2::p2cmdO53(const std::vector<std::string>& params)
{
    if (params.size() > 1 && params[0] == "D1")
    {
        try
        {
            const int idx = std::stoi(params[1].substr(1), nullptr, 16);
            if (idx < 0 || static_cast<size_t>(idx) >= files_.size())
                return;
            // Upstream self.files[::-1][idx]
            const std::string& file =
                files_[files_.size() - 1 - static_cast<size_t>(idx)];
            spawnScript(gcode_,
                        "SDCARD_PRINT_FILE FILENAME=" + file);
        }
        catch (...)
        {
            printer_->log("O53 has invalid command parameters");
        }
    }
}

void Palette2::p2cmdO88(const std::vector<std::string>& params)
{
    printer_->log("Palette 2 error detected");
    if (!params.empty())
    {
        try
        {
            const int error =
                std::stoi(params[0].substr(1), nullptr, 16);
            printer_->log(std::format("Palette 2 error code {}", error));
        }
        catch (...)
        {
            printer_->log("Unable to parse Palette 2 error");
        }
    }
}

void Palette2::p2cmdO97(const std::vector<std::string>& params)
{
    using Handler =
        std::function<void(const std::vector<std::string>&)>;
    using Matcher = std::tuple<Handler, size_t, std::vector<std::string>>;

    auto printCancelling = [this](const std::vector<std::string>&) {
        printer_->log("Print Cancelling");
        // Chain the two scripts to preserve upstream ordering.
        auto task = [] (GcodeDispatch* gcode) -> Task<void> {
            co_await gcode->runScript("CLEAR_PAUSE");
            co_await gcode->runScript("CANCEL_PRINT");
        }(gcode_);
        task.detach();
    };
    auto printCancelled = [this](const std::vector<std::string>&) {
        printer_->log("Print Cancelled");
        reset();
    };
    auto loadingOffsetStart = [this](const std::vector<std::string>&) {
        printer_->log("Waiting for user to load filament into printer");
        isLoading_ = true;
    };
    auto loadingOffset = [this](const std::vector<std::string>& p) {
        if (p.size() < 2)
            return;
        try
        {
            remainingLoadLength_ =
                std::stoll(p[1].substr(1));
        }
        catch (...)
        {
            return;
        }
        printer_->log(std::format("Loading filamant remaining {}",
                                  *remainingLoadLength_));
        if (*remainingLoadLength_ >= 0 && smartLoadTimer_)
        {
            printer_->log("Smart load filament is complete");
            reactor_->unregisterTimer(smartLoadTimer_);
            smartLoadTimer_.reset();
            isLoading_ = false;
        }
    };
    auto feedrateStart = [this](const std::vector<std::string>&) {
        printer_->log(std::format("Setting feedrate to {} for splice",
                                  feedrateSplice_));
        isSplicing_ = true;
        spawnScript(gcode_,
                    "M220 S" +
                        std::to_string(
                            static_cast<int>(feedrateSplice_ * 100)));
    };
    auto feedrateEnd = [this](const std::vector<std::string>&) {
        printer_->log(std::format("Setting feedrate to {} splice done",
                                  feedrateNormal_));
        isSplicing_ = false;
        spawnScript(gcode_,
                    "M220 S" +
                        std::to_string(
                            static_cast<int>(feedrateNormal_ * 100)));
    };

    std::vector<Matcher> matchers;
    if (isPrinting_)
    {
        matchers.emplace_back(printCancelling, 2,
                              std::vector<std::string>{"U0", "D2"});
        matchers.emplace_back(printCancelled, 2,
                              std::vector<std::string>{"U0", "D3"});
        matchers.emplace_back(loadingOffset, 2,
                              std::vector<std::string>{"U39"});
        matchers.emplace_back(loadingOffsetStart, 1,
                              std::vector<std::string>{"U39"});
    }
    matchers.emplace_back(feedrateStart, 3,
                          std::vector<std::string>{"U25", "D0"});
    matchers.emplace_back(feedrateEnd, 3,
                          std::vector<std::string>{"U25", "D1"});
    paramMatcher(matchers, params);
}

bool Palette2::paramMatcher(
    const std::vector<std::tuple<
        std::function<void(const std::vector<std::string>&)>, size_t,
        std::vector<std::string>>>& matchers,
    const std::vector<std::string>& params)
{
    for (const auto& [handler, minParams, matchParams] : matchers)
    {
        if (params.size() >= minParams)
        {
            bool res = true;
            for (size_t i = 0; i < matchParams.size(); ++i)
                if (matchParams[i] != params[i])
                    res = false;
            if (res)
            {
                handler(params);
                return true;
            }
        }
    }
    return false;
}

void Palette2::p2cmdO100(const std::vector<std::string>& /*params*/)
{
    printer_->log("Pause request from Palette 2");
    isSetupComplete_ = true;
    if (pauseResume_)
        pauseResume_->sendPauseCommand();
}

void Palette2::p2cmdO102(const std::vector<std::string>& /*params*/)
{
    auto toolheadObj = printer_->lookupObject("toolhead", nullptr);
    toolhead_ = dynamic_cast<ToolHead*>(toolheadObj.get());
    bool canExtrude = false;
    if (toolhead_)
    {
        if (auto* extruder =
                dynamic_cast<PrinterExtruder*>(toolhead_->getExtruder()))
        {
            if (Heater* heater = extruder->getHeater())
                canExtrude = heater->canExtrude();
        }
    }
    if (!canExtrude)
    {
        enqueueWrite(kSmartLoadStop);
        gcode_->respondInfo(
            "Unable to auto load filament, extruder is below minimum "
            "temp");
        return;
    }
    if (!smartLoadTimer_)
    {
        printer_->log("Smart load starting");
        smartLoadTimer_ = reactor_->registerTimer(
            [this](double et) { return runSmartLoad(et); }, Reactor::NOW);
    }
}

// ---------------------------------------------------------------------------
// Reactor timers
// ---------------------------------------------------------------------------

void Palette2::enqueueWrite(const std::string& line)
{
    writeQueue_.push_back(line);
}

void Palette2::injectDeviceLineForTesting(const std::string& line)
{
    readQueue_.push_back(line);
}

double Palette2::runRead(double eventtime)
{
    if (signalDisconnect_)
    {
        disconnect();
        return Reactor::NEVER;
    }
    if (!serial_)
        return Reactor::NEVER;

    // Non-blocking drain of the serial link into readBuffer_.
    uint8_t buf[512];
    for (;;)
    {
        const size_t n = serial_->read(buf, sizeof(buf), false);
        if (n == 0)
            break;
        for (size_t i = 0; i < n; ++i)
        {
            const uint8_t c = buf[i];
            // Upstream decodes UTF-8 with errors='ignore'; the Omega
            // protocol is ASCII so high bytes are dropped.
            if (c < 0x80)
                readBuffer_ += static_cast<char>(c);
        }
        if (n < sizeof(buf))
            break;
    }
    // Extract complete \n-terminated lines.
    for (;;)
    {
        const size_t nl = readBuffer_.find('\n');
        if (nl == std::string::npos)
            break;
        std::string line = readBuffer_.substr(0, nl + 1);
        readBuffer_.erase(0, nl + 1);
        // strip() trailing \r/whitespace like upstream line.strip()
        const auto b = line.find_first_not_of(" \t\r\n");
        if (b == std::string::npos)
            continue;
        const auto e = line.find_last_not_of(" \t\r\n");
        readQueue_.push_back(line.substr(b, e - b + 1));
    }

    // Process decoded lines.
    while (!readQueue_.empty())
    {
        const std::string line = readQueue_.front();
        readQueue_.pop_front();

        const bool isHeartbeat = (line == kHeartbeat);
        const bool isConnectionOkay =
            line.find("Connection Okay") != std::string::npos;
        if (!isHeartbeat && !isConnectionOkay)
            printer_->log(std::format("{:.3f} P2 -> : {}", eventtime,
                                      line));
        if (isHeartbeat)
        {
            heartbeat_ = eventtime;
        }
        else if (!line.empty() && line[0] == 'O')
        {
            p2cmd(line);
        }
    }
    return eventtime + kSerialTimer;
}

double Palette2::runHeartbeat(double eventtime)
{
    enqueueWrite(kHeartbeat);
    // Upstream pauses the reactor for HEARTBEAT_SEND inside this callback
    // and then checks `heartbeat < eventtime' - HEARTBEAT_TIMEOUT`
    // (effective ~8s staleness at check time, next fire ~10s later).  The
    // host2 reactor cannot pause inside a timer callback, so the check
    // runs at fire time with the full HEARTBEAT_TIMEOUT — a strictly more
    // lenient bound, and heartbeats are sent on the HEARTBEAT_SEND
    // cadence.  Documented deviation.
    if (heartbeat_ && *heartbeat_ < (eventtime - kHeartbeatTimeout))
    {
        printer_->log("P2 has not responded to heartbeat");
        if (!isPrinting_ || isSetupComplete_)
        {
            disconnect();
            return Reactor::NEVER;
        }
    }
    return eventtime + kHeartbeatSend;
}

double Palette2::runWrite(double eventtime)
{
    while (!writeQueue_.empty())
    {
        const std::string textLine = writeQueue_.front();
        writeQueue_.pop_front();
        if (textLine.empty())
            continue;
        omegaLastCommand_ = textLine;
        const std::string l = trim(textLine);
        if (l.find(kHeartbeat) == std::string::npos)
            printer_->log(std::format("{} -> P2 : {}",
                                      reactor_->monotonic(), l));
        const std::string terminated = l + "\n";
        const size_t written =
            serial_ ? serial_->write(
                          std::span<const uint8_t>(
                              reinterpret_cast<const uint8_t*>(
                                  terminated.data()),
                              terminated.size()))
                    : 0;
        if (!serial_ || written == 0)
        {
            printer_->log("Unable to communicate with the Palette 2");
            signalDisconnect_ = true;
            return Reactor::NEVER;
        }
        // Upstream writes one queued line per timer tick.
        return eventtime + kSerialTimer;
    }
    return eventtime + kSerialTimer;
}

double Palette2::runSmartLoad(double eventtime)
{
    if (!isSplicing_ && remainingLoadLength_ &&
        *remainingLoadLength_ < 0)
    {
        auto toolheadObj = printer_->lookupObject("toolhead", nullptr);
        toolhead_ = dynamic_cast<ToolHead*>(toolheadObj.get());
        if (toolhead_)
        {
            const auto [printTime, estPrintTime, lookaheadEmpty] =
                toolhead_->checkBusy(eventtime);
            const double idleTime = estPrintTime - printTime;
            if (!lookaheadEmpty || idleTime < 0.5)
            {
                return eventtime +
                       std::max(0., std::min(1., printTime - estPrintTime));
            }

            double extrude =
                static_cast<double>(std::llabs(*remainingLoadLength_));
            extrude = std::min(50., extrude / 2.);
            if (extrude <= 10.)
                extrude = 1.;
            printer_->log(std::format(
                "Smart loading {}mm filament with {}mm remaining",
                static_cast<int64_t>(extrude),
                std::llabs(*remainingLoadLength_)));

            // Upstream issues two sequential run_script calls; chain them
            // in one coroutine to preserve ordering.
            const int64_t e = static_cast<int64_t>(extrude);
            const int64_t f = autoLoadSpeed_ * 60;
            auto task = [gcode = gcode_, e, f]() -> Task<void> {
                co_await gcode->runScript("G92 E0");
                co_await gcode->runScript(
                    "G1 E" + std::to_string(e) + " F" +
                    std::to_string(f));
            }();
            task.detach();
            return Reactor::NOW;
        }
    }
    return eventtime + kAutoloadTimer;
}

// ---------------------------------------------------------------------------
// Status / registration
// ---------------------------------------------------------------------------

StatusMap Palette2::getStatus(double /*eventtime*/)
{
    StatusMap status;
    if (!omegaPings_.empty())
    {
        StatusMap ping;
        ping.items["number"] =
            statusInt(omegaPings_.back().number);
        ping.items["percent"] =
            statusDouble(omegaPings_.back().percent);
        status.items["ping"] = statusObject(std::move(ping));
    }
    else
    {
        status.items["ping"] = statusNull();
    }
    if (remainingLoadLength_)
        status.items["remaining_load_length"] =
            statusInt(*remainingLoadLength_);
    else
        status.items["remaining_load_length"] = statusNull();
    status.items["is_splicing"] = statusBool(isSplicing_);
    return status;
}

void registerPalette2Module(ModuleRegistry& registry)
{
    // palette2.load_config — bare '[palette2]' singleton section.
    registry.registerModule(
        "palette2", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<Palette2>(config);
        });
}

} // namespace tether::klipper::host
