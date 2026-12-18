/**
 * @file matrix_teststand_host.cpp
 * @brief Example: tether_klipper host for the matrix_teststand firmware.
 *
 * @details
 * This example connects to a running `matrix_teststand` firmware (the
 * MetexonKlipperAdapter AS715N EtherCAT bridge) over its Klipper MCU
 * protocol endpoint — the PTY that the firmware creates at
 * /tmp/klipper_host_mcu (override with -I when launching the firmware).
 *
 * It then:
 *
 *   - Downloads the firmware's data dictionary and synchronises the clock
 *     (KlippyHost inside KlippyInstance's motion backend).
 *   - Sends `config_stepper` for every motion axis so G-code moves are
 *     routed through the real wire protocol: MotionPlan → MotionTranslator
 *     → queue_step / set_next_step_dir / reset_step_clock.
 *   - Maps the EtherCAT/CI402 axes X/Y/Z to firmware stepper oids 0/1/2.
 *     The E axis (and any axis beyond the firmware's axis count) is bound
 *     to a firmware *dummy* stepper so stray E moves are swallowed instead
 *     of triggering the firmware's "unknown stepper oid" shutdown.
 *   - Polls `stepper_get_position` so Mainsail/Fluidd shows the real
 *     firmware position instead of the commanded target.
 *   - Serves the Moonraker-compatible HTTP/WebSocket API via
 *     KlippyHttpServer, so Fluidd or Mainsail can drive the machine.
 *
 * Custom G-code commands (sent from the Fluidd/Mainsail console):
 *
 *   TS_HOME AXIS=<0|1|2> [DIRECTION=<0|1>] [TORQUE=<1..1000>]
 *           [SPEED=<steps/s>] [STALL_TIME=<ms>] [TIMEOUT=<ms>]
 *       Sensorless homing on one drive (firmware homing_start).  Reports
 *       the result as a // comment.  Default: AXIS=0 DIRECTION=1
 *       TORQUE=500 SPEED=1000 STALL_TIME=500 TIMEOUT=10000.
 *
 *   TS_SYNC
 *       Re-anchor the host motion planner at the current toolhead
 *       position.  Only needed if you ran the simulated G28 (which does
 *       not move the firmware) and then want moves relative to a new
 *       logical origin — prefer TS_HOME + G92 instead.
 *
 *   TS_POS
 *       Print the polled firmware stepper positions as a // comment.
 *
 * Usage:
 *   matrix_teststand_host [--mcu-path PATH] [--axes N] [--port PORT]
 *                         [--steps-per-mm V] [--fluidd DIR | --mainsail DIR
 *                          | --web-root DIR] [--api-key KEY] [--no-auth]
 *
 * Coordinate notes:
 *   - The firmware position is in Klipper microsteps; 1 mm ==
 *     --steps-per-mm steps (default 800 = one motor revolution at
 *     microsteps=4 / 200 full steps).  Positions shown in the UI are
 *     firmware steps / steps-per-mm, i.e. motor revolutions.
 *   - The coordinate frame is anchored at whatever the firmware reports
 *     after boot (usually 0, or the persisted homed marker).  Use G92 to
 *     set a logical zero.
 */

#include "tether/klipper/klippy/KlippyInstance.hpp"
#include "tether/klipper/http/KlippyHttpServer.hpp"
#include "tether/klipper/transport/PipeTransport.hpp"

#include "WebUiHelpers.hpp"

#include <argparse/argparse.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <stop_token>
#include <string>
#include <thread>

using namespace tether::klipper::klippy;
using namespace tether::klipper::http;
using namespace tether::klipper::objects;
using namespace tether::klipper::examples;
using namespace tether::klipper::transport;
using namespace tether::klipper::protocol;

namespace {

// ============================================================================
// matrix_teststand firmware wire constants (must match matrix_teststand.cpp)
// ============================================================================

/// Firmware Klipper MCU clock (CONFIG_CLOCK_FREQ in klipper autoconf.h).
constexpr uint32_t kFirmwareClockHz = 50'000'000;

/// Pin byte ids published by the firmware's "pin" enumerations.
/// M<i>_step = 0x80 + 2*i, M<i>_dir = 0x81 + 2*i for i in 0..2.
constexpr uint8_t kPinStepBase = 0x80;
constexpr uint8_t kPinDirBase  = 0x81;

/// Dummy (no-op) stepper pins: PIN_DUMMY_{X,Y,Z}_{STEP,DIR}.
constexpr uint8_t kPinDummyStepBase = 0xA0;
constexpr uint8_t kPinDummyDirBase  = 0xA1;

/// Number of motion slots the host always configures: X, Y, Z, E.
constexpr size_t kAxisSlots = 4;

/// config_stepper wire format, verbatim from the firmware dictionary.
const char* kConfigStepperFmt =
    "config_stepper oid=%c step_pin=%c dir_pin=%c invert_step=%c"
    " step_pulse_ticks=%u";

/// stepper_get_position wire formats (request command / response).
const char* kGetPositionFmt = "stepper_get_position oid=%c";
const char* kPositionRespFmt = "stepper_position oid=%c pos=%i";

/// homing_start wire format, verbatim from the firmware dictionary.
const char* kHomingStartFmt =
    "homing_start request_id=%u axis=%c direction=%c torque=%hu"
    " speed=%u stall_time=%u timeout=%u";

const char* kHomingResultFmt =
    "homing_result request_id=%u axis=%c success=%c error_code=%c"
    " message=%*s";

// ============================================================================
// printer.cfg for the test-stand host
// ============================================================================

/// @brief Write a minimal cartesian printer.cfg for KlippyInstance.
/// The [mcu] section is informational only — the motion backend uses its
/// own PipeTransport, not this serial path.
void generatePrinterCfg(const std::string& path) {
    std::ofstream f(path);
    if (!f.is_open()) return;

    f << "# matrix_teststand host configuration\n";
    f << "# Auto-generated by matrix_teststand_host example\n\n";

    f << "[printer]\n";
    f << "kinematics: cartesian\n";
    f << "max_velocity: 3000\n";
    f << "max_accel: 3000\n";
    f << "max_accel_to_decel: 1500\n";
    f << "square_corner_velocity: 5.0\n\n";

    f << "[mcu]\n";
    f << "serial: /tmp/klipper_host_mcu\n\n";

    // No heater/fan/probe sections: the test stand has none.  KlippyInstance
    // still exposes the standard printer objects for the UI.
}

// ============================================================================
// Stepper wiring
// ============================================================================

/// Per-slot firmware binding: which oid and which pin bytes config_stepper
/// must use.  Slots 0..2 are X/Y/Z, slot 3 is E.
struct StepperBinding {
    uint8_t oid = 0;
    uint8_t stepPin = 0;
    uint8_t dirPin = 0;
    bool   real = false;   ///< true = EtherCAT axis, false = dummy no-op
};

/// @brief Compute the config_stepper bindings for `axisCount` real axes.
///
/// Real axes occupy the first `axisCount` of the X/Y/Z slots and use the
/// firmware M<i>_step/M<i>_dir pins.  Every remaining slot — unused XYZ
/// slots plus E — is bound to one of the three firmware dummy steppers so
/// moves on those axes are accepted and discarded.
std::array<StepperBinding, kAxisSlots>
computeBindings(int axisCount) {
    std::array<StepperBinding, kAxisSlots> bindings{};
    int dummy = 0;
    for (size_t slot = 0; slot < kAxisSlots; ++slot) {
        StepperBinding& b = bindings[slot];
        b.oid = static_cast<uint8_t>(slot);
        if (static_cast<int>(slot) < axisCount) {
            b.real = true;
            b.stepPin = static_cast<uint8_t>(kPinStepBase + 2 * slot);
            b.dirPin  = static_cast<uint8_t>(kPinDirBase  + 2 * slot);
        } else {
            // Dummy pins: 0xA0/0xA2/0xA4 step, 0xA1/0xA3/0xA5 dir.
            b.stepPin = static_cast<uint8_t>(kPinDummyStepBase + 2 * dummy);
            b.dirPin  = static_cast<uint8_t>(kPinDummyDirBase  + 2 * dummy);
            ++dummy;
        }
    }
    return bindings;
}

} // namespace

int main(int argc, char* argv[]) {
    // ------------------------------------------------------------------
    // Argument parsing
    // ------------------------------------------------------------------
    argparse::ArgumentParser program("matrix_teststand_host", "1.0",
        argparse::default_arguments::help);

    program.add_argument("--mcu-path")
        .default_value(std::string("/tmp/klipper_host_mcu"))
        .help("Klipper MCU endpoint of the matrix_teststand firmware "
              "(the PTY path, default: /tmp/klipper_host_mcu)");

    program.add_argument("--axes")
        .scan<'i', int>()
        .default_value(3)
        .help("Number of real EtherCAT axes in the firmware build "
              "(1-3, default: 3). Must match -DMATRIX_TESTSTAND_AXIS_COUNT.");

    program.add_argument("--steps-per-mm")
        .scan<'g', double>()
        .default_value(800.0)
        .help("Host steps per millimetre for X/Y/Z/E "
              "(default: 800 — one motor revolution per mm at "
              "microsteps=4, 200 full steps/rev)");

    program.add_argument("-p", "--port")
        .scan<'i', int>()
        .default_value(7125)
        .help("HTTP listen port (default: 7125)");

    program.add_argument("-w", "--web-root")
        .default_value(std::string(""))
        .help("Directory with pre-built Mainsail/Fluidd static assets");

    program.add_argument("-m", "--mainsail")
        .default_value(std::string(""))
        .help("Path to Mainsail source directory (clone+build if needed)");

    program.add_argument("-f", "--fluidd")
        .default_value(std::string(""))
        .help("Path to Fluidd source directory (clone+build if needed)");

    program.add_argument("-g", "--gcodes-root")
        .default_value(defaultDataDir("gcodes"))
        .help("G-code file root");

    program.add_argument("-c", "--config-root")
        .default_value(defaultConfigDir())
        .help("Config file root");

    program.add_argument("-l", "--logs-root")
        .default_value(defaultDataDir("logs"))
        .help("Log file root");

    program.add_argument("-k", "--api-key")
        .default_value(std::string("tether_default_api_key"))
        .help("API key for authentication");

    program.add_argument("-A", "--no-auth")
        .implicit_value(true)
        .default_value(false)
        .help("Disable authentication");

    program.add_argument("-t", "--tick-ms")
        .scan<'i', int>()
        .default_value(100)
        .help("Host tick interval in ms (default: 100, min: 10)");

    try {
        program.parse_args(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n" << program;
        return 1;
    }

    const auto mcuPath = program.get<std::string>("--mcu-path");
    const int axisCount = program.get<int>("--axes");
    const double stepsPerMm = program.get<double>("--steps-per-mm");
    const auto port = static_cast<uint16_t>(program.get<int>("--port"));
    auto webRoot = program.get<std::string>("--web-root");
    const auto mainsailDir = program.get<std::string>("--mainsail");
    const auto fluiddDir = program.get<std::string>("--fluidd");
    const auto gcodesRoot = program.get<std::string>("--gcodes-root");
    const auto configRoot = program.get<std::string>("--config-root");
    const auto logsRoot = program.get<std::string>("--logs-root");
    const auto apiKey = program.get<std::string>("--api-key");
    const bool requireAuth = !program.get<bool>("--no-auth");
    int tickMs = program.get<int>("--tick-ms");
    if (tickMs < 10) tickMs = 10;

    if (axisCount < 1 || axisCount > 3) {
        std::fprintf(stderr, "--axes must be between 1 and 3\n");
        return 1;
    }
    if (stepsPerMm <= 0.0) {
        std::fprintf(stderr, "--steps-per-mm must be positive\n");
        return 1;
    }

    // ------------------------------------------------------------------
    // Web UI directory
    // ------------------------------------------------------------------
    if (!mainsailDir.empty()) {
        std::string dist = ensureWebUi(
            mainsailDir,
            "https://github.com/mainsail-crew/mainsail.git",
            "Mainsail", "mainsail", port);
        if (!dist.empty()) webRoot = dist;
    } else if (!fluiddDir.empty()) {
        std::string dist = ensureWebUi(
            fluiddDir,
            "https://github.com/fluidd-core/fluidd.git",
            "Fluidd", "fluidd", port);
        if (!dist.empty()) webRoot = dist;
    }

    // Block SIGINT/SIGTERM before spawning threads (same pattern as
    // klipper_http): Drogon must never see them; sigwait() below handles
    // shutdown synchronously.
    sigset_t mask;
    sigemptyset(&mask);
    sigaddset(&mask, SIGINT);
    sigaddset(&mask, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &mask, nullptr);

    auto ensureDir = [](const std::string& path, const char* label) {
        std::error_code ec;
        std::filesystem::create_directories(path, ec);
        if (ec) {
            std::fprintf(stderr,
                         "Warning: cannot create %s directory '%s': %s\n",
                         label, path.c_str(), ec.message().c_str());
            std::fprintf(stderr,
                         "Use --%s DIR to specify a writable path.\n", label);
            return false;
        }
        return true;
    };
    if (!ensureDir(gcodesRoot, "gcodes-root") ||
        !ensureDir(configRoot, "config-root") ||
        !ensureDir(logsRoot, "logs-root")) {
        return 1;
    }

    const std::string printerCfgPath = configRoot + "/printer.cfg";
    if (!std::filesystem::exists(printerCfgPath)) {
        generatePrinterCfg(printerCfgPath);
        std::printf("Generated printer.cfg at %s\n", printerCfgPath.c_str());
    }

    const std::string sampleFile = "matrix_teststand_square.gcode";
    generateSampleGcode(
        (std::filesystem::path(gcodesRoot) / sampleFile).string(), 20);

    // Mainsail theme probes (see klipper_http for details).
    {
        namespace fs = std::filesystem;
        fs::path themeDir = fs::path(configRoot) / ".theme";
        std::error_code ec;
        fs::create_directories(themeDir, ec);
        for (const char* name : {"default.json", "maintenance.json"}) {
            fs::path p = themeDir / name;
            if (!fs::exists(p)) {
                std::ofstream f(p);
                if (f.is_open()) f << "{}\n";
            }
        }
    }

    std::printf("=== matrix_teststand host (tether_klipper + Fluidd/Mainsail) ===\n\n");
    std::printf("Configuration:\n");
    std::printf("  MCU endpoint:    %s\n", mcuPath.c_str());
    std::printf("  Real axes:       %d\n", axisCount);
    std::printf("  Steps per mm:    %.1f (%.0f steps = 1 motor rev)\n",
                stepsPerMm, stepsPerMm);
    std::printf("  HTTP port:       %u\n", port);
    std::printf("  Web root:        %s\n",
                webRoot.empty() ? "(disabled)" : webRoot.c_str());
    std::printf("  G-code root:     %s\n", gcodesRoot.c_str());
    std::printf("  Config root:     %s\n", configRoot.c_str());
    std::printf("  Logs root:       %s\n", logsRoot.c_str());
    std::printf("  Auth required:   %s\n", requireAuth ? "yes" : "no");
    std::printf("  Tick:            %d ms\n\n", tickMs);
    std::fflush(stdout);

    // ------------------------------------------------------------------
    // KlippyInstance + motion backend over the firmware PTY
    // ------------------------------------------------------------------
    KlippyInstanceConfig instCfg;
    instCfg.udsConfig.socketPath = "";   // no UDS listener needed
    instCfg.udsConfig.configFile = printerCfgPath;
    instCfg.sdcardDir = gcodesRoot;
    instCfg.configPath = printerCfgPath;
    instCfg.firmwareVersion = "matrix-teststand-host-1.0.0";

    auto mb = std::make_shared<MotionBackendConfig>();
    mb->hostTransport = std::make_shared<PipeTransport>(PipeTransportConfig{
        .devicePath = mcuPath,
        .baudRate = 115200,           // PTY: baud is meaningless but must
                                      // be non-zero (0 = B0 hang-up)
        .ownsFds = true,
    });
    // deviceTransport stays null: the device is the real firmware — there
    // is no in-process KlipperDevice to pump.
    mb->clockFreqHz = kFirmwareClockHz;
    mb->stepsPerMm = {stepsPerMm, stepsPerMm, stepsPerMm, stepsPerMm};
    mb->axisOids = {0, 1, 2, 3};
    mb->sampleIntervalSec = 0.0002;
    mb->autoConnect = true;
    instCfg.motionBackend = mb;

    KlippyInstance inst(instCfg);
    auto& server = inst.server();
    inst.loadConfig(printerCfgPath);
    inst.setSimTickDt(tickMs / 1000.0);

    server.registerFileRoot("gcodes", gcodesRoot, true);
    server.registerFileRoot("config", configRoot, true);
    server.registerFileRoot("logs", logsRoot, false);

    if (auto gcodeObj = inst.gcodeObject()) {
        // No G-code help text for the test stand — the UI falls back to
        // an empty macro list, which is fine.
        (void)gcodeObj;
    }

    server.setState(PrinterState::Ready, "matrix_teststand host ready");
    inst.toolheadObject()->setHomedAxes("");
    inst.setToolheadPosition({0.0, 0.0, 0.0, 0.0});
    inst.mcuObject()->setMcuVersion("matrix-teststand-fw");
    inst.mcuObject()->setFreq(kFirmwareClockHz);
    server.registerPowerDevice("printer", "on");
    server.registerPowerDevice("lights", "off");

    server.emitGcodeResponse("// matrix_teststand host started");
    server.emitGcodeResponse(
        "// G1/G0 moves go to the real firmware. TS_HOME AXIS=0 for "
        "sensorless homing, TS_POS for firmware positions, TS_SYNC to "
        "re-anchor the planner.");

    // ------------------------------------------------------------------
    // Stepper configuration on the firmware
    // ------------------------------------------------------------------
    auto* host = inst.motionHost();
    const bool hostReady = host && host->isReady();

    // Polled firmware positions (step counts) per oid.
    std::array<int32_t, kAxisSlots> fwSteps{};
    std::array<bool, kAxisSlots> fwStepsValid{};

    if (hostReady) {
        const auto bindings = computeBindings(axisCount);
        for (const auto& b : bindings) {
            const bool ok = host->sendCommand(kConfigStepperFmt, {
                ParamValue{static_cast<int32_t>(b.oid)},
                ParamValue{static_cast<int32_t>(b.stepPin)},
                ParamValue{static_cast<int32_t>(b.dirPin)},
                ParamValue{0},                    // invert_step (ignored)
                ParamValue{100},                  // step_pulse_ticks (ignored)
            });
            std::printf("config_stepper oid=%u step_pin=0x%02X%s: %s\n",
                        b.oid, b.stepPin, b.real ? "" : " (dummy)",
                        ok ? "sent" : "FAILED");
        }

        // stepper_position responses feed the UI position readback.
        host->onResponse(kPositionRespFmt,
            [&fwSteps, &fwStepsValid](const std::vector<ParamValue>& params) {
                if (params.size() < 2) return;
                const int oid = params[0].integer;
                if (oid >= 0 && oid < static_cast<int>(kAxisSlots)) {
                    fwSteps[oid] = params[1].integer;
                    fwStepsValid[oid] = true;
                }
            });

        // homing_result → G-code console response.
        host->onResponse(kHomingResultFmt,
            [&server](const std::vector<ParamValue>& params) {
                // params: request_id, axis, success, error_code, message(bytes)
                if (params.size() < 5) return;
                const bool success = params[2].integer != 0;
                std::string msg;
                if (!params[4].bytes.empty()) {
                    msg.assign(reinterpret_cast<const char*>(params[4].bytes.data()),
                               params[4].bytes.size());
                    // Strip trailing NUL if the firmware included one.
                    while (!msg.empty() && msg.back() == '\0') msg.pop_back();
                }
                server.emitGcodeResponse(std::string("// homing_result axis=") +
                    std::to_string(params[1].integer) +
                    (success ? " success" : " FAILED") +
                    (msg.empty() ? "" : " — " + msg));
            });
    } else {
        std::fprintf(stderr,
            "WARNING: motion backend is not ready — the firmware at %s "
            "did not answer the Klipper handshake. Is matrix_teststand "
            "running? (The HTTP UI will still start, but G-code moves "
            "will not reach the drives.)\n", mcuPath.c_str());
    }

    // ------------------------------------------------------------------
    // Custom G-code commands
    // ------------------------------------------------------------------
    uint32_t homingRequestId = 1;
    inst.gcode().callbacks().custom =
        [&inst, host, hostReady, &fwSteps, &fwStepsValid, &homingRequestId,
         stepsPerMm, axisCount](const GcodeLine& g) {
        const std::string code = g.code;
        if (code == "TS_HOME") {
            if (!hostReady || !host) {
                inst.server().emitGcodeResponse(
                    "!! TS_HOME: motion backend not connected");
                return;
            }
            const int axis = g.getNamedInt("AXIS", 0);
            const int dir  = g.getNamedInt("DIRECTION", 1);
            const int torque = g.getNamedInt("TORQUE", 500);
            const uint32_t speed =
                static_cast<uint32_t>(g.getNamedDouble("SPEED", 1000.0));
            const uint32_t stall =
                static_cast<uint32_t>(g.getNamedDouble("STALL_TIME", 500.0));
            const uint32_t timeout =
                static_cast<uint32_t>(g.getNamedDouble("TIMEOUT", 10000.0));
            if (axis < 0 || axis >= axisCount) {
                inst.server().emitGcodeResponse(
                    "!! TS_HOME: AXIS out of range for this firmware build");
                return;
            }
            const bool ok = host->sendCommand(kHomingStartFmt, {
                ParamValue{static_cast<int32_t>(homingRequestId++)},
                ParamValue{axis},
                ParamValue{dir},
                ParamValue{torque},
                ParamValue{static_cast<int32_t>(speed)},
                ParamValue{static_cast<int32_t>(stall)},
                ParamValue{static_cast<int32_t>(timeout)},
            });
            inst.server().emitGcodeResponse(
                ok ? "// TS_HOME: homing_start sent (result follows)"
                   : "!! TS_HOME: sendCommand failed");
        } else if (code == "TS_SYNC") {
            // Re-anchor the motion planner at the current toolhead
            // position (needed only if the simulated G28 moved the
            // logical position without moving the firmware).
            if (inst.motionDispatcher()) {
                inst.motionDispatcher()->setPosition(
                    inst.toolheadObject()->position());
            }
            inst.server().emitGcodeResponse("// TS_SYNC: planner re-anchored");
        } else if (code == "TS_POS") {
            std::string line = "// firmware positions (steps):";
            for (size_t i = 0; i < kAxisSlots; ++i) {
                if (i >= static_cast<size_t>(axisCount) && i != 3) continue;
                if (!fwStepsValid[i]) continue;
                const char* names[kAxisSlots] = {"X", "Y", "Z", "E"};
                line += " " + std::string(names[i]) + "=" +
                        std::to_string(fwSteps[i]);
            }
            inst.server().emitGcodeResponse(line);
        }
    };

    // ------------------------------------------------------------------
    // HTTP/WebSocket transport for Fluidd/Mainsail
    // ------------------------------------------------------------------
    HttpServerConfig httpCfg;
    httpCfg.port = port;
    httpCfg.apiKey = apiKey;
    httpCfg.requireAuth = requireAuth;
    httpCfg.gcodesRoot = gcodesRoot;
    httpCfg.configRoot = configRoot;
    httpCfg.logsRoot = logsRoot;
    httpCfg.webRoot = webRoot;
    httpCfg.trustedClients = {"127.0.0.1", "::1",
                              "172.16.0.0/12", "192.168.0.0/16"};

    auto httpServer = std::make_shared<KlippyHttpServer>(server, httpCfg);
    if (!httpServer->start()) {
        std::fprintf(stderr, "Failed to start HTTP server on port %u\n", port);
        return 1;
    }
    std::printf("HTTP/WebSocket server listening on port %u\n", port);
    if (!webRoot.empty()) {
        std::printf("Serving web UI static assets from %s\n", webRoot.c_str());
        std::printf("\nOpen http://localhost:%u/ in a browser "
                    "(Fluidd or Mainsail).\n", port);
    } else {
        std::printf("\nNo web UI configured. Use --fluidd DIR, --mainsail DIR\n");
        std::printf("or --web-root DIR.\n");
        std::printf("\nRaw API available at http://localhost:%u/\n", port);
    }
    std::printf("\nPress Ctrl+C to stop.\n\n");
    std::fflush(stdout);

    // ------------------------------------------------------------------
    // Tick thread: KlippyInstance tick + firmware position polling
    // ------------------------------------------------------------------
    const auto bindings = computeBindings(axisCount);
    std::jthread tickThread([&](std::stop_token st) {
        const auto tickDur = std::chrono::milliseconds(tickMs);
        int tickCount = 0;
        while (!st.stop_requested()) {
            std::this_thread::sleep_for(tickDur);
            ++tickCount;

            {
                std::lock_guard<std::recursive_mutex> lock(inst.mutex());
                inst.tick();   // pumps motionHost (responses) too

                // Poll firmware stepper positions ~2x per second and feed
                // the UI objects so Mainsail shows real positions.
                if (hostReady && host && (tickCount % std::max(1, 1000 / tickMs / 2) == 0)) {
                    for (const auto& b : bindings) {
                        if (!b.real) continue;
                        host->sendCommand(kGetPositionFmt,
                            {ParamValue{static_cast<int32_t>(b.oid)}});
                    }
                    // Convert the freshest polled positions to mm and
                    // update toolhead / motion_report (machine coords).
                    std::array<double, 4> pos{0, 0, 0, 0};
                    bool any = false;
                    for (size_t slot = 0; slot < kAxisSlots; ++slot) {
                        if (!fwStepsValid[slot]) continue;
                        if (slot == 3) continue;   // E: dummy, always 0
                        pos[slot] = static_cast<double>(fwSteps[slot]) / stepsPerMm;
                        any = true;
                    }
                    if (any) {
                        if (inst.toolheadObject())
                            inst.toolheadObject()->setPosition(pos);
                        if (inst.motionReportObject()) {
                            inst.motionReportObject()->setPosition(pos);
                            inst.motionReportObject()->setVelocity(0.0);
                        }
                    }
                }

                inst.updateSystemStats();
                inst.updateMcuStats(1000 + tickCount * 10,
                                    500 + tickCount * 5, 0, 0.002);
            }
        }
    });

    // ------------------------------------------------------------------
    // Wait for shutdown
    // ------------------------------------------------------------------
    int sig = 0;
    sigwait(&mask, &sig);

    std::printf("\nShutting down (received signal %d)...\n", sig);
    tickThread.request_stop();
    tickThread.join();
    httpServer->stop();
    std::printf("Done.\n");

    return 0;
}
