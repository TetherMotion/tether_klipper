// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file SimPrinter.hpp
 * @brief Master simulated printer for examples.
 *
 * @details
 * Bundles the pieces a master printer needs to run a real config against a
 * virtual MCU, in the shape the KlippyInstance facade examples used:
 *
 *   - writes the supplied printer.cfg text into a private temp dir,
 *   - substitutes the @SIM_TEMP@ token with that dir (for
 *     [temperature_host] sensor_path files and friends),
 *   - pre-creates every @SIM_TEMP@ sensor_path file at ambient 25 °C,
 *   - owns a device::SimulatedMcu (KlipperDevice + TrsyncEmu + loopback),
 *   - owns a host::HostInstance wired to the sim over the loopback
 *     transport factory,
 *   - drives the reactor synchronously via Reactor::pause() so examples
 *     keep the old exec-and-print feel: start() blocks until
 *     klippy:ready, exec() blocks until the command batch completes.
 *
 * The device clock tracks wall time (SimulatedMcu::pump) and the MCU
 * serial clock estimate is pinned to the known device clock each pump —
 * the same ground-truth pinning tests/klipper/master_mcu_fixture.hpp uses,
 * needed because the trsync expire-extension chain has only ~25 ms of
 * scheduling slack.
 *
 * Heaters: use sensor_type = temperature_host with
 * sensor_path = @SIM_TEMP@/<name>, then call bindHeater(<object>, <name>)
 * so pump() advances a first-order thermal model toward the object's
 * reported target.  M109/M190 complete in real time (~20-60 s for a
 * 200 °C soak depending on the time constant).
 */
#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unistd.h>
#include <vector>

#include "tether/klipper/device/SimulatedMcu.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/HostInstance.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace Tether::Examples {

namespace host = tether::klipper::host;
namespace device = tether::klipper::device;
namespace klipperxport = tether::klipper::transport;

/// Options for SimPrinter (namespace scope so default member
/// initializers are visible while SimPrinter is still incomplete).
struct SimPrinterOptions {
    /// MCU clock frequency for the simulated device.
    uint32_t clockFreqHz = 180000000;
    /// Reactor pause quantum per pump() call (seconds, real time).
    double stepSeconds = 0.001;
    /// First-order heater time constant for bindHeater() models.
    double heaterTauSeconds = 5.0;
    /// Ambient temperature written to fresh sensor_path files (°C).
    double ambientTempC = 25.0;
    /**
     * @brief Number of simulated MCUs.  Each 'mcu*' config section is
     * wired to its own SimulatedMcu in section order; configs with more
     * MCU sections than this reuse devices round-robin (single-device
     * behavior for the default of 1).
     */
    size_t simulatedMcuCount = 1;
    /// Forward to HostInstance start args (debugoutput, ...).
    host::StartArgs startArgs;
    /**
     * @brief Write the (substituted) config to this path instead of the
     * private temp dir.  For examples that expose printer.cfg to users
     * (configfile settings, file browser); the file persists after the
     * SimPrinter is destroyed.  Empty = tempDir()/printer.cfg.
     */
    std::string configPath;
};

class SimPrinter {
public:
    using Options = SimPrinterOptions;

    /**
     * @brief Write @p configText (with @SIM_TEMP@ substitution) to a
     * private printer.cfg and construct the sim + host.  Call start()
     * to run the connect sequence.
     */
    explicit SimPrinter(std::string configText, Options opts = {})
        : opts_(opts)
    {
        const size_t nSims = opts_.simulatedMcuCount
                                 ? opts_.simulatedMcuCount
                                 : size_t{1};
        for (size_t i = 0; i < nSims; ++i)
            sims_.push_back(std::make_unique<device::SimulatedMcu>(
                device::SimulatedMcu::standard(opts_.clockFreqHz)));
        tempDir_ = std::filesystem::temp_directory_path() /
                   ("tether_sim_" + std::to_string(::getpid()) + "_" +
                    std::to_string(nextId_++));
        std::filesystem::create_directories(tempDir_);

        // @SIM_TEMP@ -> private temp dir, then pre-create every
        // sensor_path file found under it at ambient temperature so
        // temperature_host sensors never hit a missing file.
        std::string cfg = configText;
        const std::string token = "@SIM_TEMP@";
        size_t pos = 0;
        while ((pos = cfg.find(token, pos)) != std::string::npos) {
            cfg.replace(pos, token.size(), tempDir_.string());
            pos += tempDir_.string().size();
        }
        for (size_t p = 0; (p = cfg.find("sensor_path", p)) !=
                            std::string::npos; ) {
            const size_t eq = cfg.find('=', p);
            if (eq == std::string::npos)
                break;
            size_t b = eq + 1;
            while (b < cfg.size() && (cfg[b] == ' ' || cfg[b] == '\t'))
                ++b;
            size_t e = b;
            while (e < cfg.size() && cfg[e] != '\n' && cfg[e] != '\r' &&
                   cfg[e] != ' ' && cfg[e] != '\t' && cfg[e] != '#')
                ++e;
            const std::string path = cfg.substr(b, e - b);
            if (path.rfind(tempDir_.string(), 0) == 0)
                writeTempFile(path, opts_.ambientTempC);
            p = e;
        }

        configPath_ = opts_.configPath.empty()
                          ? (tempDir_ / "printer.cfg").string()
                          : opts_.configPath;
        {
            const auto parent =
                std::filesystem::path(configPath_).parent_path();
            if (!parent.empty()) {
                std::error_code ec;
                std::filesystem::create_directories(parent, ec);
            }
            std::ofstream out(configPath_);
            out << cfg;
        }

        host::HostInstance::Options hopts;
        hopts.startArgs = opts_.startArgs;
        hopts.startArgs.configFile = configPath_;
        // Each 'mcu*' section gets its own simulated device, assigned
        // in MCU-creation order (primary 'mcu' first, then 'mcu <name>'
        // sections in config order).  Extra sections beyond
        // simulatedMcuCount wrap around.
        hopts.mcuTransportFactory =
            [this, nextSim = size_t{0}](const std::string&,
                                        const std::string&)
                mutable
                -> std::shared_ptr<klipperxport::IByteStreamTransport> {
            auto& sim = *sims_[nextSim++ % sims_.size()];
            return sim.hostTransport();
        };
        inst_ = std::make_unique<host::HostInstance>(std::move(hopts));

        inst_->printer().setLogSink([](const std::string& msg) {
            std::fprintf(stderr, "[klippy] %s\n", msg.c_str());
        });
        inst_->printer().registerEventHandler(
            "klippy:ready",
            [this](const host::EventArgs&) -> host::StatusValue {
                ready_ = true;
                return host::statusNull();
            });
        inst_->printer().registerEventHandler(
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
        if (auto* g = dynamic_cast<host::GcodeDispatch*>(
                inst_->printer().lookupObject("gcode", nullptr).get())) {
            gcode_ = g;
            g->registerOutputHandler([this](const std::string& msg) {
                responses_.push_back(msg);
            });
        }
    }

    ~SimPrinter()
    {
        try {
            std::error_code ec;
            std::filesystem::remove_all(tempDir_, ec);
        } catch (...) {
        }
    }

    SimPrinter(const SimPrinter&) = delete;
    SimPrinter& operator=(const SimPrinter&) = delete;

    const std::string& configPath() const { return configPath_; }
    /// Private temp dir; @SIM_TEMP@ in the config expands to this.
    const std::filesystem::path& tempDir() const { return tempDir_; }

    host::HostInstance& instance() { return *inst_; }
    host::Printer& printer() { return inst_->printer(); }
    device::SimulatedMcu& sim() { return *sims_.front(); }
    const std::vector<std::unique_ptr<device::SimulatedMcu>>& sims() const
    {
        return sims_;
    }

    bool isReady() const { return ready_; }

    /// Captured gcode output (respondInfo/respondRaw lines).
    const std::vector<std::string>& responses() const { return responses_; }
    void clearResponses() { responses_.clear(); }

    /**
     * @brief Run the connect sequence: pump the reactor until
     * klippy:ready (or throw on timeout / printer halt).
     */
    void start(int maxIterations = 120000)
    {
        inst_->start();
        pumpUntil(
            [this] {
                if (ready_)
                    return true;
                const auto [msg, cat] = inst_->printer().stateMessage();
                if (cat == "error" || cat == "shutdown")
                    throw std::runtime_error("SimPrinter: printer halted "
                                             "during connect: " + msg);
                return false;
            },
            maxIterations);
        if (!ready_)
            throw std::runtime_error("SimPrinter: connect timed out");
    }

    /// One pump iteration: pin MCU clock estimate, advance the device,
    /// update thermal files, then let the reactor dispatch for dt.
    void pump(double dt = -1.0)
    {
        if (dt < 0.)
            dt = opts_.stepSeconds;
        // Pin the serial clock estimate to the exact device-clock /
        // monotonic mapping (see file doc).
        if (!mcu_)
            mcu_ = dynamic_cast<host::Mcu*>(
                inst_->printer().lookupObject("mcu", nullptr).get());
        if (mcu_) {
            mcu_->serial().setClockEst(
                static_cast<double>(
                    sims_.front()->device().clock().frequency()),
                inst_->reactor().monotonic(),
                static_cast<int64_t>(
                    sims_.front()->device().clock().ticks64()));
        }
        // Slave the device clock to the reactor monotonic delta (the
        // master fixture's syncDeviceClock pattern): pump() advances
        // monotonic by stepSeconds per call regardless of wall time,
        // so a wall-clocked device would let estPrintTime drift ahead
        // and skip stepgen windows (e.g. the G28 retract move).
        const double mt0 = inst_->reactor().monotonic();
        for (auto& sim : sims_)
            sim->pumpDevice();
        updateThermal(dt);
        inst_->reactor().pause(inst_->reactor().monotonic() + dt);
        const double elapsed = inst_->reactor().monotonic() - mt0;
        for (auto& sim : sims_)
            sim->advanceClockSeconds(elapsed);
    }

    template <typename Pred>
    bool pumpUntil(Pred pred, int maxIter = 60000)
    {
        for (int i = 0; i < maxIter; ++i) {
            pump();
            if (pred())
                return true;
        }
        return pred();
    }

    /**
     * @brief Execute one gcode line and pump until the command batch
     * completes — plus any detached homing it launched (master G28 runs
     * as a reactor task since gcode handlers are synchronous; upstream
     * blocks inside the command, so callers see the same ordering).
     * Captured responses accumulate in responses().
     */
    void exec(const std::string& gcode, int maxIterations = 600000)
    {
        if (!gcode_)
            throw std::runtime_error("SimPrinter: gcode object missing");
        auto done = gcode_->processCommands({gcode}, false);
        if (!pumpUntil([&] { return done.test(); }, maxIterations))
            throw std::runtime_error("SimPrinter: gcode timed out: " +
                                     gcode);
        if (!homing_)
            homing_ = dynamic_cast<host::PrinterHoming*>(
                inst_->printer().lookupObject("homing", nullptr).get());
        if (homing_ &&
            !pumpUntil([this] { return !homing_->homingBusy(); },
                       maxIterations))
            throw std::runtime_error("SimPrinter: homing timed out: " +
                                     gcode);
    }

    /**
     * @brief Print "> cmd", run it, pump until @p waitMarker appears in
     * the newly captured responses (empty = command dispatch only),
     * then print what the command produced.
     *
     * Commands whose handlers schedule detached reactor work (G28,
     * BED_MESH_CALIBRATE, Z_TILT_ADJUST, ...) complete their gcode
     * batch immediately; exec() already waits out homing, and
     * waitMarker covers the rest — the same pattern master tests use
     * (sendAndWait on an output substring).
     */
    void execAndPrint(const std::string& gcode,
                      const std::string& waitMarker = {},
                      int maxIterations = 900000)
    {
        std::printf("  > %s\n", gcode.c_str());
        const size_t mark = responses_.size();
        exec(gcode);
        if (!waitMarker.empty() &&
            !pumpUntil(
                [&] {
                    for (size_t i = mark; i < responses_.size(); ++i)
                        if (responses_[i].find(waitMarker) !=
                            std::string::npos)
                            return true;
                    return false;
                },
                maxIterations))
            throw std::runtime_error("SimPrinter: marker not seen: " +
                                     waitMarker);
        for (size_t i = mark; i < responses_.size(); ++i) {
            std::fputs(responses_[i].c_str(), stdout);
            if (responses_[i].empty() || responses_[i].back() != '\n')
                std::fputc('\n', stdout);
        }
        std::fflush(stdout);
    }

    /**
     * @brief Drive a first-order thermal model for a heater object:
     * temp approaches the object's reported "target" status field with
     * time constant opts_.heaterTauSeconds, written (milli-°C) to
     * tempDir()/fileName each pump.  @p objectName is the printer object
     * name ("heater_bed", "extruder", "heater_generic hotend", ...).
     * The file is created immediately if absent.
     */
    void bindHeater(const std::string& objectName,
                    const std::string& fileName)
    {
        const auto path = tempDir_ / fileName;
        if (!std::filesystem::exists(path))
            writeTempFile(path.string(), opts_.ambientTempC);
        ThermalBinding b;
        b.objectName = objectName;
        b.fileName = fileName;
        b.tempC = opts_.ambientTempC;
        heaters_.push_back(std::move(b));
    }

    /// Ask the host to exit the reactor loop (for run()-style users).
    void requestExit(const std::string& result = "exit")
    {
        inst_->requestExit(result);
    }

private:
    struct ThermalBinding {
        std::string objectName;
        std::string fileName;
        double tempC;
    };

    inline static int nextId_ = 0;

    void writeTempFile(const std::string& path, double tempC)
    {
        std::filesystem::create_directories(
            std::filesystem::path(path).parent_path());
        std::ofstream out(path, std::ios::trunc);
        out << static_cast<long long>(tempC * 1000.0) << "\n";
    }

    void updateThermal(double dt)
    {
        if (heaters_.empty())
            return;
        const double eventtime = inst_->reactor().monotonic();
        const double k = 1.0 - std::exp(-dt / opts_.heaterTauSeconds);
        for (auto& b : heaters_) {
            double target = b.tempC;
            if (auto obj = inst_->printer().lookupObject(b.objectName,
                                                         nullptr)) {
                if (obj->hasGetStatus()) {
                    const host::StatusMap st = obj->getStatus(eventtime);
                    const auto it = st.items.find("target");
                    if (it != st.items.end()) {
                        if (const double* t =
                                std::get_if<double>(&it->second.data))
                            target = *t;
                        else if (const int64_t* t =
                                     std::get_if<int64_t>(&it->second.data))
                            target = static_cast<double>(*t);
                    }
                }
            }
            b.tempC += (target - b.tempC) * k;
            writeTempFile((tempDir_ / b.fileName).string(), b.tempC);
        }
    }

    Options opts_;
    // Declaration order matters: inst_ is destroyed before sims_ so
    // the host (which holds the loopback host transports) dies first.
    std::vector<std::unique_ptr<device::SimulatedMcu>> sims_;
    std::unique_ptr<host::HostInstance> inst_;
    std::filesystem::path tempDir_;
    std::string configPath_;
    host::GcodeDispatch* gcode_ = nullptr;
    host::Mcu* mcu_ = nullptr;
    host::PrinterHoming* homing_ = nullptr;
    bool ready_ = false;
    std::vector<std::string> responses_;
    std::vector<ThermalBinding> heaters_;
};

/// Print a host::StatusValue in a JSON-ish form (recursive).
inline void printStatusValue(const host::StatusValue& v, int indent = 0);

inline void printStatusMap(const host::StatusMap& st, int indent = 0)
{
    const std::string pad(static_cast<size_t>(indent), ' ');
    for (const auto& [k, v] : st.items) {
        std::printf("%s%s = ", pad.c_str(), k.c_str());
        printStatusValue(v, indent + 2);
    }
}

inline void printStatusObject(const std::string& name,
                              host::PrinterObject& obj,
                              double eventtime = 0.)
{
    if (!obj.hasGetStatus()) {
        std::printf("  %s: (no status)\n", name.c_str());
        return;
    }
    std::printf("  %s:\n", name.c_str());
    printStatusMap(obj.getStatus(eventtime), 4);
}

inline void printStatusValue(const host::StatusValue& v, int indent)
{
    const std::string pad(static_cast<size_t>(indent), ' ');
    if (const bool* b = std::get_if<bool>(&v.data)) {
        std::printf("%s\n", *b ? "true" : "false");
    } else if (const int64_t* i = std::get_if<int64_t>(&v.data)) {
        std::printf("%lld\n", static_cast<long long>(*i));
    } else if (const double* d = std::get_if<double>(&v.data)) {
        std::printf("%.4f\n", *d);
    } else if (const std::string* s = std::get_if<std::string>(&v.data)) {
        std::printf("\"%s\"\n", s->c_str());
    } else if (const auto* l =
                   std::get_if<std::unique_ptr<host::StatusList>>(
                       &v.data)) {
        std::printf("[list with %zu elements]\n", (*l)->items.size());
    } else if (const auto* m =
                   std::get_if<std::unique_ptr<host::StatusMap>>(
                       &v.data)) {
        std::printf("{object with %zu keys}\n", (*m)->items.size());
    } else {
        (void)pad;
        std::printf("null\n");
    }
}

/// [mcu] + [printer] header shared by simBaseConfig and
/// configs that need extra sections (multi-Z slaves, leveling modules).
inline std::string simConfigHeader()
{
    return std::string(
        "[mcu]\n"
        "serial = /tmp/tether_sim_printer\n"
        "\n"
        "[printer]\n"
        "kinematics = cartesian\n"
        "max_velocity = 200\n"
        "max_accel = 2000\n"
        "max_z_velocity = 50\n"
        "max_z_accel = 200\n"
        "\n");
}

/// Full [stepper_<axis>] section: pins on mcu:PC<pinBase>+0/1, endstop
/// on +8, homing speeds set (the 5 mm/s default makes the ~300 mm
/// overshoot take a minute per axis).
inline std::string simStepperSection(char axis, int pinBase,
                                     const char* positionMin = "0",
                                     const char* positionMax = "200")
{
    return std::string("[stepper_") + axis + "]\n" +
           "step_pin = mcu:PC" + std::to_string(pinBase) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(pinBase + 1) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n" +
           "endstop_pin = mcu:PC" + std::to_string(pinBase + 8) + "\n" +
           "position_min = " + positionMin + "\n" +
           "position_max = " + positionMax + "\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n" +
           "homing_speed = 200\n" +
           "second_homing_speed = 100\n" +
           "homing_retract_dist = 2\n" +
           "homing_retract_speed = 100\n";
}

/// Motor-params-only slave stepper section ([stepper_z1] etc.) — joins
/// the base rail via LookupMultiRail's name+N scan; position limits and
/// the endstop live on the base section.  @p stepPin/@p dirPin are full
/// pin names ("PC7", "PA0", ... — the device dict enumerates PA/PB/PC).
inline std::string simZSlaveSection(const char* name,
                                    const char* stepPin,
                                    const char* dirPin)
{
    return std::string("[") + name + "]\n" +
           "step_pin = mcu:" + stepPin + "\n" +
           "dir_pin = mcu:" + dirPin + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n";
}

/// Minimal cartesian printer.cfg boilerplate for SimPrinter: header +
/// XYZ steppers with endstops.  Z has position_min = -20 so probe
/// descends have travel.  Append module sections ([extruder],
/// [bed_mesh], [gcode_macro ...], ...).
inline std::string simBaseConfig()
{
    return simConfigHeader() +
           simStepperSection('x', 0) + simStepperSection('y', 2) +
           simStepperSection('z', 4, "-20");
}

} // namespace Tether::Examples
