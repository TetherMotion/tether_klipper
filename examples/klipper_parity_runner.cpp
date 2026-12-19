/**
 * @file klipper_parity_runner.cpp
 * @brief P5.4 parity fixture runner: master behavior recorder.
 *
 * @details
 * Consumes tests/klipper/parity/fixtures/*.cfg through the master stack
 * (SimPrinter = device::SimulatedMcu + host::HostInstance) and records,
 * per fixture, the evidence the parity matrix needs:
 *
 *   - startup result (ready / error / timeout) and error text,
 *   - loaded printer object names,
 *   - registered gcode command names,
 *   - per-object status key names,
 *   - probe gcode output (STATUS + an invalid command),
 *   - klippy log lines captured during startup.
 *
 * Motion-behavior cells are not exercised here (fixtures carry no
 * motion scripts); they stay N/A or are filled by dedicated scenario
 * tests when populating the matrix (P5.5).
 *
 * Usage: klipper_parity_runner <printer.cfg> [more.cfg ...]
 * Output: one report block per fixture on stdout.
 */

#include "common/SimPrinter.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace host = tether::klipper::host;

namespace {

std::string readFile(const std::string& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error("cannot open " + path);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

std::string join(const std::vector<std::string>& items,
                 const std::string& sep = ", ")
{
    std::string out;
    for (size_t i = 0; i < items.size(); ++i) {
        if (i)
            out += sep;
        out += items[i];
    }
    return out;
}

/// Top-level status key names for one printer object (guarded: some
/// objects throw from getStatus before their modules finish wiring).
std::vector<std::string> statusKeys(host::PrinterObject& obj,
                                    double eventtime)
{
    std::vector<std::string> keys;
    try {
        host::StatusMap st = obj.getStatus(eventtime);
        for (const auto& [k, _] : st.items)
            keys.push_back(k);
    } catch (...) {
        keys.push_back("<getStatus threw>");
    }
    return keys;
}

void runFixture(const std::string& cfgPath)
{
    std::printf("=== fixture: %s\n", cfgPath.c_str());

    std::string cfgText;
    try {
        cfgText = readFile(cfgPath);
    } catch (const std::exception& e) {
        std::printf("startup: ERROR %s\n", e.what());
        return;
    }

    Tether::Examples::SimPrinter::Options opts;
    opts.heaterTauSeconds = 2.0;
    // One simulated device per 'mcu'/'mcu <name>' section so multi-MCU
    // configs get independent endpoints (SimPrinter assigns them in
    // section order).
    {
        size_t mcuSections = 0;
        std::istringstream lines(cfgText);
        std::string line;
        while (std::getline(lines, line)) {
            if (line.rfind("[mcu", 0) == 0 &&
                (line.size() == 4 || line[4] == ' ' || line[4] == ']'))
                ++mcuSections;
        }
        opts.simulatedMcuCount = std::max<size_t>(mcuSections, 1);
    }

    std::unique_ptr<Tether::Examples::SimPrinter> sim;
    std::vector<std::string> logs;
    try {
        sim = std::make_unique<Tether::Examples::SimPrinter>(cfgText, opts);
        sim->printer().setLogSink(
            [&logs](const std::string& m) { logs.push_back(m); });
    } catch (const std::exception& e) {
        std::printf("startup: ERROR ctor: %s\n", e.what());
        return;
    }

    // -- startup ---------------------------------------------------------
    std::string startup = "READY";
    try {
        sim->start();
    } catch (const std::exception& e) {
        const auto [msg, cat] = sim->printer().stateMessage();
        startup = "ERROR [" + cat + "] " + msg + " | " + e.what();
    }
    std::printf("startup: %s\n", startup.c_str());
    if (!logs.empty()) {
        std::printf("log:\n");
        for (const auto& l : logs)
            std::printf("  %s\n", l.c_str());
    }
    if (startup.rfind("READY", 0) != 0)
        return;  // no objects/commands/status without a live printer

    // -- objects ---------------------------------------------------------
    // Module factories may legitimately return nullptr (upstream stores
    // None in printer.objects for factory-only sections like
    // [adc_temperature]); those have no object/status.
    std::vector<std::string> objects;
    std::vector<std::string> moduleOnly;
    for (const auto& [name, obj] : sim->printer().lookupObjects())
        (obj ? objects : moduleOnly).push_back(name);
    std::printf("objects: %s\n", join(objects).c_str());
    if (!moduleOnly.empty())
        std::printf("module_only: %s\n", join(moduleOnly).c_str());

    // -- commands --------------------------------------------------------
    if (auto* g = dynamic_cast<host::GcodeDispatch*>(
            sim->printer().lookupObject("gcode", nullptr).get())) {
        std::printf("commands: %s\n",
                    join(g->registeredCommands()).c_str());
    }

    // -- status keys -----------------------------------------------------
    const double eventtime = sim->instance().reactor().monotonic();
    for (const auto& [name, obj] : sim->printer().lookupObjects()) {
        if (!obj)
            continue;
        const auto keys = statusKeys(*obj, eventtime);
        std::printf("status %s: %s\n", name.c_str(),
                    join(keys, " ").c_str());
    }

    // -- probe output ----------------------------------------------------
    sim->clearResponses();
    try {
        sim->exec("STATUS");
    } catch (const std::exception& e) {
        std::printf("probe STATUS: ERROR %s\n", e.what());
    }
    try {
        sim->exec("PARITY_INVALID_CMD");
    } catch (const std::exception& e) {
        std::printf("probe PARITY_INVALID_CMD: ERROR %s\n", e.what());
    }
    const auto& resp = sim->responses();
    if (resp.empty()) {
        std::printf("output: <none>\n");
    } else {
        std::printf("output:\n");
        for (const auto& line : resp)
            std::printf("  %s\n", line.c_str());
    }

    // -- motion probe ----------------------------------------------------
    // G28 exercises kinematics + endstop/trsync emulation end to end;
    // GET_POSITION afterwards reports the homed position.  Failures are
    // recorded, not fatal — they are parity evidence.
    sim->clearResponses();
    std::string motionResult = "n/a";
    try {
        sim->exec("G28");
        sim->exec("GET_POSITION");
        motionResult = "ok";
    } catch (const std::exception& e) {
        motionResult = std::string("ERROR ") + e.what();
    }
    std::printf("motion_probe: %s\n", motionResult.c_str());
    const auto& mresp = sim->responses();
    if (!mresp.empty()) {
        std::printf("motion_output:\n");
        for (const auto& line : mresp)
            std::printf("  %s\n", line.c_str());
    }
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: %s <printer.cfg> [more.cfg ...]\n", argv[0]);
        return 2;
    }
    for (int i = 1; i < argc; ++i)
        runFixture(argv[i]);
    return 0;
}
