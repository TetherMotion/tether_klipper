/**
 * @file tether_klippy.cpp
 * @brief Production klippy host executable — C++ port of upstream
 *        klippy/klippy.py main(): CLI parsing, PTY/file gcode input,
 *        logfile/stderr logging, start_args metadata, and the
 *        restart loop (new Reactor+Printer per attempt).
 *
 * Usage: tether_klippy [options] <config file>
 *   -i, --debuginput FILE    read commands from file instead of tty port
 *   -I, --input-tty NAME    input tty name (default /tmp/printer)
 *   -a, --api-server PATH   api server unix domain socket filename
 *   -l, --logfile FILE      write log to file instead of stderr
 *   -v                      enable debug messages
 *   -o, --debugoutput FILE  write output to file instead of serial port
 *   -d, --dictionary SPEC   file to read for mcu protocol dictionary
 *                           ([mcu_name=]file, repeatable)
 *       --import-test       perform a module registration test
 */

#include "tether/klipper/host/HostInstance.hpp"
#include "tether/klipper/host/KlippyFileLogger.hpp"
#include "tether/klipper/host/Util.hpp"

#include <chrono>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <functional>
#include <getopt.h>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

#ifndef TETHER_KLIPPER_VERSION
#define TETHER_KLIPPER_VERSION "0.0.0"
#endif

namespace {

using namespace tether::klipper::host;

void usage(const char* prog)
{
    std::fprintf(stderr,
                 "Usage: %s [options] <config file>\n"
                 "Options:\n"
                 "  -i, --debuginput <file>   read commands from file\n"
                 "                            instead of from tty port\n"
                 "  -I, --input-tty <name>    input tty name\n"
                 "                            (default /tmp/printer)\n"
                 "  -a, --api-server <path>   api server unix domain\n"
                 "                            socket filename\n"
                 "  -l, --logfile <file>      write log to file instead\n"
                 "                            of stderr\n"
                 "  -v                        enable debug messages\n"
                 "  -o, --debugoutput <file>  write output to file instead\n"
                 "                            of to serial port\n"
                 "  -d, --dictionary <spec>   file to read for mcu protocol\n"
                 "                            dictionary ([mcu=]file)\n"
                 "      --import-test         perform a module import test\n",
                 prog);
}

/// Upstream arg_dictionary: `-d file` -> key "dictionary",
/// `-d mcu=file` -> key "dictionary_mcu".
void addDictionaryEntry(StartArgs& args, const std::string& spec)
{
    std::string key = "dictionary";
    std::string fname = spec;
    auto eq = spec.find('=');
    if (eq != std::string::npos) {
        key = "dictionary_" + spec.substr(0, eq);
        fname = spec.substr(eq + 1);
    }
    args.dictionary[key] = fname;
}

/// Simple log sink shared by stderr and the logfile path (upstream
/// queuelogger equivalent — lines are already formatted by callers).
class LogSink {
public:
    explicit LogSink(std::ostream& os) : os_(os) {}

    void operator()(const std::string& msg)
    {
        os_ << msg << '\n';
        os_.flush();
    }

private:
    std::ostream& os_;
};

std::string joinArgs(int argc, char** argv)
{
    std::string out;
    for (int i = 0; i < argc; ++i) {
        if (i)
            out += ' ';
        out += argv[i];
    }
    return out;
}

} // namespace

int main(int argc, char** argv)
{
    StartArgs startArgs;
    startArgs.startReason = "startup";
    startArgs.softwareVersion =
        std::string("tether_klipper ") + TETHER_KLIPPER_VERSION;

    std::string inputTty = "/tmp/printer";
    std::string logfile;
    bool verbose = false;
    std::vector<std::string> dictionarySpecs;
    bool importTest = false;
    std::vector<std::string> positional;

    static const option longOpts[] = {
        {"debuginput", required_argument, nullptr, 'i'},
        {"input-tty", required_argument, nullptr, 'I'},
        {"api-server", required_argument, nullptr, 'a'},
        {"logfile", required_argument, nullptr, 'l'},
        {"verbose", no_argument, nullptr, 'v'},
        {"debugoutput", required_argument, nullptr, 'o'},
        {"dictionary", required_argument, nullptr, 'd'},
        {"import-test", no_argument, nullptr, 1000},
        {nullptr, 0, nullptr, 0},
    };

    int opt;
    while ((opt = getopt_long(argc, argv, "i:I:a:l:vo:d:", longOpts,
                              nullptr)) != -1) {
        switch (opt) {
        case 'i': startArgs.debuginput = optarg; break;
        case 'I': inputTty = optarg; break;
        case 'a': startArgs.apiserver = optarg; break;
        case 'l': logfile = optarg; break;
        case 'v': verbose = true; break;
        case 'o': startArgs.debugoutput = optarg; break;
        case 'd': dictionarySpecs.emplace_back(optarg); break;
        case 1000: importTest = true; break;
        default:
            usage(argv[0]);
            return 2;
        }
    }
    for (int i = optind; i < argc; ++i)
        positional.emplace_back(argv[i]);

    if (importTest) {
        // Upstream import_test(): constructing HostInstance registers all
        // module families — construction failure = broken module.
        HostInstance inst;
        return 0;
    }

    if (positional.size() != 1) {
        usage(argv[0]);
        return 2;
    }
    startArgs.configFile = positional.front();

    // Upstream: gcode_fd comes from --debuginput file or a fresh PTY.
    int gcodeFd = -1;
    if (startArgs.debuginput.has_value() &&
        !startArgs.debuginput->empty()) {
        gcodeFd = ::open(startArgs.debuginput->c_str(), O_RDONLY);
        if (gcodeFd < 0) {
            std::fprintf(stderr, "Unable to open debuginput '%s': %s\n",
                         startArgs.debuginput->c_str(),
                         std::strerror(errno));
            return 1;
        }
    } else {
        try {
            gcodeFd = createPty(inputTty);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "Unable to create PTY '%s': %s\n",
                         inputTty.c_str(), e.what());
            return 1;
        }
    }
    startArgs.gcodeFd = gcodeFd;

    // Upstream merges -d/--dictionary into start_args only alongside
    // --debugoutput.
    if (startArgs.debugoutput.has_value()) {
        for (const auto& spec : dictionarySpecs)
            addDictionaryEntry(startArgs, spec);
    }

    // Logfile (upstream queuelogger.setup_bg_logging: midnight rotation +
    // rollover info) or stderr.
    std::unique_ptr<KlippyFileLogger> fileLogger;
    LogSink errSink(std::cerr);
    std::function<void(const std::string&)> emit;
    if (!logfile.empty()) {
        fileLogger = std::make_unique<KlippyFileLogger>(logfile);
        if (!fileLogger->isOpen()) {
            std::fprintf(stderr, "Unable to open logfile '%s'\n",
                         logfile.c_str());
            ::close(gcodeFd);
            return 1;
        }
        startArgs.logFile = logfile;
        emit = [fl = fileLogger.get()](const std::string& m) { (*fl)(m); };
    } else {
        emit = errSink;
    }
    auto log = [&](const std::string& msg) { emit(msg); };

    const bool warnNoLog = logfile.empty() && !startArgs.debugoutput;
    log("Starting Klippy...");
    if (warnNoLog)
        log("WARNING: No log file specified! Severe timing issues may "
                "result!");

    // Upstream versions block (logged to file logger or surfaced on the
    // restart rollover path).
    startArgs.cpuInfo = getCpuInfo();
    startArgs.device = getDeviceInfo();
    startArgs.linuxVersion = getLinuxVersion();
    const std::string versions =
        "Args: " + joinArgs(argc, argv) + "\n"
        "Git version: " + startArgs.softwareVersion + "\n"
        "CPU: " + startArgs.cpuInfo + "\n"
        "Device: " + startArgs.device + "\n"
        "Linux: " + startArgs.linuxVersion + "\n"
        "C++: tether_klipper " TETHER_KLIPPER_VERSION;
    if (!logfile.empty())
        log(versions);

    (void)verbose; // master log lines carry no severity levels yet.

    int exitCode = 0;
    // Upstream restart loop: new reactor + printer per attempt. The file
    // logger (bglogger) survives restarts; rollover info is cleared and
    // the versions block re-registered each attempt.
    while (true) {
        if (fileLogger) {
            fileLogger->clearRolloverInfo();
            fileLogger->setRolloverInfo("versions", versions);
        }
        HostInstance::Options opts;
        opts.startArgs = startArgs;
        HostInstance inst(std::move(opts));
        inst.printer().setLogSink(emit);
        if (fileLogger)
            inst.printer().setRolloverInfoForwarder(
                [fl = fileLogger.get()](const std::string& n,
                                        const std::optional<std::string>& i) {
                    fl->setRolloverInfo(n, i);
                });

        const std::string result = inst.run();
        if (result == exit_reason::kExit ||
            result == exit_reason::kErrorExit) {
            exitCode = (result == exit_reason::kErrorExit) ? -1 : 0;
            break;
        }
        log("Restarting printer");
        startArgs.startReason = result;
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }

    ::close(gcodeFd);
    return exitCode;
}
