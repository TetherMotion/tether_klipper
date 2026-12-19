/**
 * @file matrix_teststand_host.cpp
 * @brief Example: tether_klipper master host for the matrix_teststand firmware.
 *
 * @details
 * This example connects to a running `matrix_teststand` firmware (the
 * MetexonKlipperAdapter AS715N EtherCAT bridge) over its Klipper MCU
 * protocol endpoint — the PTY that the firmware creates at
 * /tmp/klipper_host_mcu (override with --mcu-path).
 *
 * It runs the master stack directly — no KlippyInstance facade:
 *
 *   - host::HostInstance owns the Printer/Reactor; the [mcu] transport
 *     is a PipeTransport onto the firmware PTY (dictionary download,
 *     clocksync and config exchange all run the real wire protocol).
 *   - printer.cfg carries real [stepper_x/y/z/e] sections, so G-code
 *     moves flow MotionPlan -> kinematics -> MCUStepper -> queue_step /
 *     set_next_step_dir / reset_step_clock on the firmware.
 *   - The EtherCAT/CI402 axes X/Y/Z map to firmware stepper oids 0/1/2.
 *     The E axis (and any XYZ slot beyond --axes) is bound to a firmware
 *     *dummy* stepper so stray E moves are swallowed instead of
 *     triggering the firmware's "unknown stepper oid" shutdown.
 *   - klippy::KlippyServer + KlippyServerMaster mirror the master object
 *     registry into the Moonraker-compatible API, and KlippyHttpServer
 *     serves it to Fluidd/Mainsail.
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
 *       Re-anchor the kinematics/toolhead position at the latest polled
 *       firmware stepper positions.  Only needed if you ran a homing
 *       cycle that moved the firmware without updating the logical
 *       position — prefer TS_HOME + G92 instead.
 *
 *   TS_POS
 *       Print the polled firmware stepper positions as a // comment.
 *
 * Firmware pin names
 * ------------------
 * The generated printer.cfg references stepper pins by name
 * (`mcu:M<i>_step`, `mcu:PIN_DUMMY_<n>_STEP`, ...).  These names must
 * match the pin declarations in the firmware's data dictionary — they
 * are the natural names for the byte ids documented below, but if the
 * firmware build uses different pin names, adjust generatePrinterCfg().
 *
 *   Pin byte ids published by the firmware's "pin" enumerations:
 *   M<i>_step = 0x80 + 2*i, M<i>_dir = 0x81 + 2*i for i in 0..2.
 *   Dummy (no-op) stepper pins: 0xA0/0xA2/0xA4 step, 0xA1/0xA3/0xA5 dir.
 *   Cartesian rails also require an endstop_pin per axis; the generated
 *   config uses dedicated always-open dummy inputs PIN_ENDSTOP_X/Y/Z
 *   (the firmware must expose them — homing is done via TS_HOME, the
 *   endstops only satisfy config validation and QUERY_ENDSTOPS).
 *   The dummy [extruder] needs a PWM pin PIN_HEATER_E (firmware must
 *   implement the PWM commands) and reads a constant 25 °C
 *   temperature_host file written next to printer.cfg.
 *
 * Usage:
 *   matrix_teststand_host [--mcu-path PATH] [--axes N] [--port PORT]
 *                         [--steps-per-mm V] [--fluidd DIR | --mainsail DIR
 *                          | --web-root DIR] [--api-key KEY] [--no-auth]
 *
 * Coordinate notes:
 *   - The firmware position is in Klipper microsteps; 1 mm ==
 *     --steps-per-mm steps (default 800 = one motor revolution at
 *     microsteps=4 / 200 full steps).  Positions shown by TS_POS are
 *     raw firmware steps.
 *   - The coordinate frame is anchored at whatever the firmware reports
 *     after boot (usually 0, or the persisted homed marker).  Use G92 to
 *     set a logical zero.
 */

#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/HostInstance.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/KlippyServerMaster.hpp"
#include "tether/klipper/http/KlippyHttpServer.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"
#include "tether/klipper/transport/PipeTransport.hpp"

#include "WebUiHelpers.hpp"

#include <argparse/argparse.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <ctime>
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
#include <variant>

using namespace tether::klipper::examples;

namespace host = tether::klipper::host;
namespace klipsrv = tether::klipper::klippy;
namespace http = tether::klipper::http;
namespace xport = tether::klipper::transport;
namespace proto = tether::klipper::protocol;

namespace {

// ============================================================================
// matrix_teststand firmware wire constants (must match matrix_teststand.cpp)
// ============================================================================

/// Number of motion slots the host always configures: X, Y, Z, E.
constexpr size_t kAxisSlots = 4;

/// stepper_get_position wire formats (request command / response).
const char* kGetPositionFmt = "stepper_get_position oid=%c";
const char* kPositionRespName = "stepper_position";

/// homing_start wire format, verbatim from the firmware dictionary.
const char* kHomingStartFmt =
    "homing_start request_id=%u axis=%c direction=%c torque=%hu"
    " speed=%u stall_time=%u timeout=%u";

const char* kHomingResultName = "homing_result";

// ============================================================================
// printer.cfg for the test-stand host
// ============================================================================

/// Firmware pin names assumed by the generated config (see file header).
/// Real axes: M<i>_step / M<i>_dir.  Dummies cycle PIN_DUMMY_<n>_*.
/// Axes also need an endstop_pin (cartesian rails require one); the
/// test stand has no endstops, so each axis gets a dedicated always-open
/// dummy input pin PIN_ENDSTOP_<AXIS> that the firmware must expose.
std::string fwStepPinName(int slot, bool real)
{
    if (real)
        return "M" + std::to_string(slot) + "_step";
    return "PIN_DUMMY_" + std::to_string(slot % 3) + "_STEP";
}

std::string fwDirPinName(int slot, bool real)
{
    if (real)
        return "M" + std::to_string(slot) + "_dir";
    return "PIN_DUMMY_" + std::to_string(slot % 3) + "_DIR";
}

/// @brief Write a cartesian printer.cfg for the master stack.
///
/// Three [stepper_*] sections (X/Y/Z) plus an [extruder] give
/// kinematics, the planner and MCUStepper objects real motion.
/// rotation_distance is chosen so that 200 full steps * microsteps=4
/// yields --steps-per-mm steps/mm (rotation_distance = 800/stepsPerMm
/// mm per motor revolution).
///
/// @p extruderTempPath is the temperature_host sensor file for the
/// dummy extruder (created by the caller, constant 25 °C).
void generatePrinterCfg(const std::string& path, int axisCount,
                        double stepsPerMm,
                        const std::string& extruderTempPath)
{
    std::ofstream f(path);
    if (!f.is_open()) return;

    const double rotationDistance = 800.0 / stepsPerMm;

    f << "# matrix_teststand host configuration\n";
    f << "# Auto-generated by matrix_teststand_host example\n\n";

    f << "[printer]\n";
    f << "kinematics: cartesian\n";
    f << "max_velocity: 3000\n";
    f << "max_accel: 3000\n";
    f << "square_corner_velocity: 5.0\n\n";

    f << "[mcu]\n";
    f << "serial: /tmp/klipper_host_mcu\n\n";

    for (size_t slot = 0; slot < kAxisSlots; ++slot) {
        const bool real = static_cast<int>(slot) < axisCount;
        if (slot == 3) {
            // [extruder]: dummy E axis.  Bound to a firmware dummy
            // stepper so stray E moves are swallowed instead of
            // triggering the firmware's "unknown stepper oid" shutdown.
            // The heater is fake: temperature_host reads a constant
            // 25 °C file and min_extrude_temp=0 keeps can_extrude on.
            f << "[extruder]\n";
            f << "step_pin: mcu:" << fwStepPinName(3, false) << "\n";
            f << "dir_pin: mcu:" << fwDirPinName(3, false) << "\n";
            f << "rotation_distance: " << rotationDistance << "\n";
            f << "microsteps: 4\n";
            f << "filament_diameter: 1.75\n";
            f << "nozzle_diameter: 0.4\n";
            f << "sensor_type: temperature_host\n";
            f << "sensor_path: " << extruderTempPath << "\n";
            f << "heater_pin: mcu:PIN_HEATER_E\n";
            f << "control: watermark\n";
            f << "min_temp: 0\n";
            f << "max_temp: 300\n";
            f << "min_extrude_temp: 0\n";
            f << "max_extrude_only_distance: 1000\n";
            f << "max_extrude_cross_section: 100\n";
            f << "\n";
            continue;
        }
        f << "[stepper_" << static_cast<char>('x' + slot) << "]\n";
        f << "step_pin: mcu:" << fwStepPinName(static_cast<int>(slot), real)
          << "\n";
        f << "dir_pin: mcu:" << fwDirPinName(static_cast<int>(slot), real)
          << "\n";
        f << "rotation_distance: " << rotationDistance << "\n";
        f << "microsteps: 4\n";
        // Cartesian rails require an endstop_pin.  The test stand
        // has none — bind a dedicated always-open dummy input so
        // config loads and QUERY_ENDSTOPS reports "open".  Homing
        // itself is done via TS_HOME, never G28.
        char axis = static_cast<char>('X' + slot);
        f << "endstop_pin: mcu:PIN_ENDSTOP_" << axis << "\n";
        f << "position_min: 0\n";
        f << "position_max: 200\n";
        f << "position_endstop: 0\n";
        f << "homing_positive_dir: false\n";
        f << "homing_speed: 200\n";
        f << "second_homing_speed: 100\n";
        f << "homing_retract_dist: 2\n";
        f << "homing_retract_speed: 100\n";
        f << "\n";
    }
}

// ============================================================================
// Stepper wiring / firmware position polling
// ============================================================================

/// Per-slot firmware binding mirroring the generated config: real axes
/// use M<i> pins, everything else a dummy stepper.
struct StepperBinding {
    uint8_t oid = 0;
    bool   real = false;
};

std::array<StepperBinding, kAxisSlots> computeBindings(int axisCount)
{
    std::array<StepperBinding, kAxisSlots> bindings{};
    for (size_t slot = 0; slot < kAxisSlots; ++slot) {
        bindings[slot].oid = static_cast<uint8_t>(slot);
        bindings[slot].real = static_cast<int>(slot) < axisCount;
    }
    return bindings;
}

/// Read a numeric field out of a ResponseParams (StatusMap) value.
double statusNumber(const host::StatusValue& v, double def = 0.0)
{
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    return def;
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
        .default_value(500)
        .help("Position-poll interval in ms (default: 500)");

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
    const int tickMs = std::max(50, program.get<int>("--tick-ms"));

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
    // Constant-temperature file for the dummy [extruder]'s
    // temperature_host sensor (25.0 °C in milli-degrees).
    const std::string extruderTempPath = configRoot + "/extruder_temp";
    {
        std::ofstream tf(extruderTempPath, std::ios::trunc);
        if (tf.is_open()) tf << "25000\n";
    }
    if (!std::filesystem::exists(printerCfgPath)) {
        generatePrinterCfg(printerCfgPath, axisCount, stepsPerMm,
                           extruderTempPath);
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

    std::printf("=== matrix_teststand host (master + Fluidd/Mainsail) ===\n\n");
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
    std::printf("  Position poll:   %d ms\n\n", tickMs);
    std::fflush(stdout);

    // ------------------------------------------------------------------
    // HostInstance over the firmware PTY
    // ------------------------------------------------------------------
    host::HostInstance::Options hopts;
    hopts.startArgs.configFile = printerCfgPath;
    hopts.startArgs.softwareVersion = "matrix-teststand-host-1.0.0";
    hopts.mcuTransportFactory =
        [mcuPath](const std::string&, const std::string&)
            -> std::shared_ptr<xport::IByteStreamTransport> {
        return std::make_shared<xport::PipeTransport>(
            xport::PipeTransportConfig{
                .devicePath = mcuPath,
                .baudRate = 115200,   // PTY: baud is meaningless but must
                                      // be non-zero (0 = B0 hang-up)
                .ownsFds = true,
            });
        };

    host::HostInstance inst(std::move(hopts));
    auto& printer = inst.printer();
    auto& reactor = inst.reactor();

    printer.setLogSink([](const std::string& msg) {
        std::fprintf(stderr, "[klippy] %s\n", msg.c_str());
    });

    std::atomic<bool> ready{false};
    printer.registerEventHandler(
        "klippy:ready",
        [&ready](const host::EventArgs&) -> host::StatusValue {
            ready = true;
            return host::statusNull();
        });
    printer.registerEventHandler(
        "klippy:notify_mcu_error",
        [](const host::EventArgs& args) -> host::StatusValue {
            std::string detail;
            if (args.size() > 1) {
                if (const auto* m = std::get_if<
                        std::unique_ptr<host::StatusMap>>(
                        &args[1].data)) {
                    if (m && *m) {
                        auto it = (*m)->items.find("error");
                        if (it != (*m)->items.end()) {
                            if (const auto* s = std::get_if<
                                    std::string>(&it->second.data))
                                detail = *s;
                        }
                    }
                }
            }
            std::fprintf(stderr, "[klippy] MCU error: %s\n",
                         detail.c_str());
            return host::statusNull();
        });

    // KlippyServer is the Moonraker API service layer; the master bridge
    // mirrors printer objects/endpoints into it once klippy is ready.
    klipsrv::KlippyServer server;
    server.registerFileRoot("gcodes", gcodesRoot, true);
    server.registerFileRoot("config", configRoot, true);
    server.registerFileRoot("logs", logsRoot, false);
    server.registerPowerDevice("printer", "on");
    server.registerPowerDevice("lights", "off");

    server.emitGcodeResponse("// matrix_teststand host started");
    server.emitGcodeResponse(
        "// G1/G0 moves go to the real firmware. TS_HOME AXIS=0 for "
        "sensorless homing, TS_POS for firmware positions, TS_SYNC to "
        "re-anchor the toolhead at the firmware position.");

    // ------------------------------------------------------------------
    // Reactor thread: connect sequence + position polling + custom
    // firmware commands.  Everything below runs on the reactor thread.
    // ------------------------------------------------------------------
    const auto bindings = computeBindings(axisCount);

    // Polled firmware positions (microsteps) per oid; written by the
    // stepper_position response handler, read by TS_POS/TS_SYNC.
    std::array<int32_t, kAxisSlots> fwSteps{};
    std::array<bool, kAxisSlots> fwStepsValid{};
    uint32_t homingRequestId = 1;

    host::Mcu* mcu = nullptr;
    host::ToolHead* toolhead = nullptr;
    host::GcodeDispatch* gcode = nullptr;

    inst.start();  // schedule the klippy connect sequence
    std::thread reactorThread([&] { inst.run(); });

    // Wait for klippy:ready.  Like upstream klippy, the MCU connect
    // keeps retrying forever — we only leave on a printer halt or
    // SIGINT/SIGTERM (sigwait-style poll below handles both phases).
    int sig = 0;
    auto waitSignal = [&]() -> bool {
        timespec ts{0, 200'000'000};  // 200 ms
        siginfo_t si{};
        if (sigtimedwait(&mask, &si, &ts) > 0) {
            sig = si.si_signo;
            return true;
        }
        return false;
    };
    const auto waitStart = std::chrono::steady_clock::now();
    bool noted = false;
    while (!ready.load()) {
        const auto [msg, cat] = printer.stateMessage();
        if (cat == "shutdown" || cat == "error") {
            std::fprintf(stderr, "Printer halted during connect: %s\n",
                         msg.c_str());
            inst.requestExit("exit");
            reactorThread.join();
            return 1;
        }
        if (!noted &&
            std::chrono::steady_clock::now() - waitStart >
                std::chrono::seconds(5)) {
            std::fprintf(stderr,
                         "Still waiting for the firmware at %s "
                         "(state: %s) — it keeps retrying.\n",
                         mcuPath.c_str(), msg.c_str());
            noted = true;
        }
        if (waitSignal())
            break;
    }
    if (!ready.load()) {
        // Signal during connect: shut the reactor down and leave.
        std::printf("\nShutting down (received signal %d)...\n", sig);
        inst.requestExit("exit");
        reactorThread.join();
        return 0;
    }

    // Post-connect wiring must run on the reactor thread.
    std::unique_ptr<klipsrv::KlippyServerMaster> bridge;
    std::atomic<bool> wired{false};
    reactor.post([&] {
        mcu = dynamic_cast<host::Mcu*>(
            printer.lookupObject("mcu", nullptr).get());
        toolhead = dynamic_cast<host::ToolHead*>(
            printer.lookupObject("toolhead", nullptr).get());
        gcode = dynamic_cast<host::GcodeDispatch*>(
            printer.lookupObject("gcode", nullptr).get());

        if (mcu) {
            // Firmware position readback: stepper_position responses
            // carry an oid, so per-oid handlers coexist with the
            // MCUStepper query waiters (which use the one-shot path).
            for (const auto& b : bindings) {
                if (!b.real)
                    continue;
                mcu->serial().registerResponse(
                    [&fwSteps, &fwStepsValid](const host::ResponseParams& p) {
                        const auto it = p.items.find("pos");
                        if (it == p.items.end())
                            return;
                        const auto oit = p.items.find("oid");
                        if (oit == p.items.end())
                            return;
                        const int oid =
                            static_cast<int>(statusNumber(oit->second));
                        if (oid >= 0 &&
                            oid < static_cast<int>(kAxisSlots)) {
                            fwSteps[oid] = static_cast<int32_t>(
                                statusNumber(it->second));
                            fwStepsValid[oid] = true;
                        }
                    },
                    kPositionRespName,
                    static_cast<uint8_t>(b.oid));
            }

            // homing_result -> Moonraker g-code console.
            mcu->registerSerialResponse(
                [&server](const host::ResponseParams& p) {
                    const auto num = [&](const char* k) -> double {
                        auto it = p.items.find(k);
                        return it == p.items.end()
                                   ? 0.
                                   : statusNumber(it->second);
                    };
                    std::string msg;
                    if (const auto it = p.items.find("message");
                        it != p.items.end()) {
                        if (const auto* s =
                                std::get_if<std::string>(&it->second.data))
                            msg = *s;
                        while (!msg.empty() && msg.back() == '\0')
                            msg.pop_back();
                    }
                    const bool success = num("success") != 0.;
                    server.emitGcodeResponse(
                        std::string("// homing_result axis=") +
                        std::to_string(static_cast<int>(num("axis"))) +
                        (success ? " success" : " FAILED") +
                        (msg.empty() ? "" : " — " + msg));
                },
                kHomingResultName);
        } else {
            std::fprintf(stderr,
                         "WARNING: no 'mcu' printer object — firmware "
                         "commands and position polling disabled.\n");
        }

        // Position polling + custom G-code commands.
        reactor.registerTimer(
            [&](double eventtime) {
                (void)eventtime;
                if (mcu) {
                    for (const auto& b : bindings) {
                        if (!b.real)
                            continue;
                        try {
                            mcu->sendCommand(kGetPositionFmt,
                                {proto::ParamValue{
                                    static_cast<int32_t>(b.oid)}});
                        } catch (const std::exception&) {
                        }
                    }
                }
                return reactor.monotonic() + tickMs / 1000.0;
            },
            reactor.monotonic() + tickMs / 1000.0);

        if (gcode) {
            auto respond = [](host::GcodeCommand& gcmd,
                              const std::string& msg) {
                if (gcmd.responder())
                    gcmd.responder()->respondInfo(msg);
            };

            gcode->registerCommand(
                "TS_HOME",
                [&mcu, &server, &homingRequestId, axisCount,
                 respond](host::GcodeCommand& gcmd) {
                    if (!mcu) {
                        respond(gcmd,
                                "!! TS_HOME: MCU not connected");
                        return;
                    }
                    const int axis = static_cast<int>(
                        gcmd.getFloat("AXIS", 0.));
                    const int dir = static_cast<int>(
                        gcmd.getFloat("DIRECTION", 1.));
                    const int torque = static_cast<int>(
                        gcmd.getFloat("TORQUE", 500.));
                    const uint32_t speed = static_cast<uint32_t>(
                        gcmd.getFloat("SPEED", 1000.));
                    const uint32_t stall = static_cast<uint32_t>(
                        gcmd.getFloat("STALL_TIME", 500.));
                    const uint32_t timeout = static_cast<uint32_t>(
                        gcmd.getFloat("TIMEOUT", 10000.));
                    if (axis < 0 || axis >= axisCount) {
                        respond(gcmd,
                                "!! TS_HOME: AXIS out of range for this "
                                "firmware build");
                        return;
                    }
                    try {
                        mcu->sendCommand(kHomingStartFmt,
                            {proto::ParamValue{
                                 static_cast<int32_t>(homingRequestId++)},
                             proto::ParamValue{axis},
                             proto::ParamValue{dir},
                             proto::ParamValue{torque},
                             proto::ParamValue{static_cast<int32_t>(speed)},
                             proto::ParamValue{static_cast<int32_t>(stall)},
                             proto::ParamValue{
                                 static_cast<int32_t>(timeout)}});
                        respond(gcmd,
                                "// TS_HOME: homing_start sent (result "
                                "follows)");
                    } catch (const std::exception& e) {
                        respond(gcmd,
                                std::string("!! TS_HOME: ") + e.what());
                    }
                });

            gcode->registerCommand(
                "TS_SYNC",
                [&toolhead, &fwSteps, &fwStepsValid, stepsPerMm,
                 respond](host::GcodeCommand& gcmd) {
                    if (!toolhead) {
                        respond(gcmd, "!! TS_SYNC: no toolhead object");
                        return;
                    }
                    // Re-anchor kinematics at the polled firmware
                    // positions (falls back to the current logical
                    // position for axes without fresh data).
                    host::Coord pos = toolhead->getPosition();
                    for (size_t slot = 0; slot < kAxisSlots &&
                         slot < pos.size(); ++slot) {
                        if (!fwStepsValid[slot] || slot == 3)
                            continue;
                        pos[slot] = static_cast<double>(fwSteps[slot]) /
                                    stepsPerMm;
                    }
                    toolhead->setPosition(pos);
                    respond(gcmd,
                            "// TS_SYNC: toolhead re-anchored at firmware "
                            "position");
                });

            gcode->registerCommand(
                "TS_POS",
                [&fwSteps, &fwStepsValid, axisCount,
                 respond](host::GcodeCommand& gcmd) {
                    std::string line = "// firmware positions (steps):";
                    static const char* kNames[kAxisSlots] = {
                        "X", "Y", "Z", "E"};
                    for (size_t i = 0; i < kAxisSlots; ++i) {
                        if (i >= static_cast<size_t>(axisCount) && i != 3)
                            continue;
                        if (!fwStepsValid[i])
                            continue;
                        line += " " + std::string(kNames[i]) + "=" +
                                std::to_string(fwSteps[i]);
                    }
                    respond(gcmd, line);
                });
        }

        // KlippyServerMaster bridge: touches reactor state in its ctor.
        bridge = std::make_unique<klipsrv::KlippyServerMaster>(server,
                                                           printer);
        wired = true;
    });
    while (!wired.load())
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

    std::printf("KlippyServer created with %zu endpoints and %zu objects\n",
                server.listEndpoints().size(),
                server.listObjects().size());

    // ------------------------------------------------------------------
    // HTTP/WebSocket transport for Fluidd/Mainsail
    // ------------------------------------------------------------------
    http::HttpServerConfig httpCfg;
    httpCfg.port = port;
    httpCfg.apiKey = apiKey;
    httpCfg.requireAuth = requireAuth;
    httpCfg.gcodesRoot = gcodesRoot;
    httpCfg.configRoot = configRoot;
    httpCfg.logsRoot = logsRoot;
    httpCfg.webRoot = webRoot;
    httpCfg.trustedClients = {"127.0.0.1", "::1",
                              "172.16.0.0/12", "192.168.0.0/16"};

    auto httpServer = std::make_shared<http::KlippyHttpServer>(server,
                                                             httpCfg);
    if (!httpServer->start()) {
        std::fprintf(stderr, "Failed to start HTTP server on port %u\n",
                     port);
        inst.requestExit("exit");
        reactorThread.join();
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
    // Wait for shutdown
    // ------------------------------------------------------------------
    sigwait(&mask, &sig);

    std::printf("\nShutting down (received signal %d)...\n", sig);
    inst.requestExit("exit");
    reactorThread.join();
    httpServer->stop();
    std::printf("Done.\n");

    return 0;
}
