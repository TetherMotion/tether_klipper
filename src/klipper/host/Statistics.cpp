/**
 * @file Statistics.cpp
 * @brief Port of klippy/extras/statistics.py (pinned Klipper commit).
 */

#include "tether/klipper/host/Statistics.hpp"

#include <chrono>
#include <ctime>
#include <format>
#include <fstream>
#include <utility>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream time.process_time() — CPU time consumed by this process.
/// std::clock() is the closest portable equivalent (CLOCKS_PER_SEC ticks).
double processTime()
{
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
}

} // namespace

// ---------------------------------------------------------------------------
// PrinterSysStats
// ---------------------------------------------------------------------------

PrinterSysStats::PrinterSysStats(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    // Upstream opens /proc/meminfo once; failure is non-fatal.
    memFile_.open("/proc/meminfo");
    if (!memFile_)
        memFile_.clear(); // keep the stream object but mark it unusable
    printer_->registerEventHandler(
        "klippy:disconnect",
        [this](const EventArgs&) -> StatusValue {
            disconnect();
            return statusNull();
        });
}

void PrinterSysStats::disconnect()
{
    if (memFile_.is_open())
        memFile_.close();
}

std::pair<bool, std::string> PrinterSysStats::stats(double /*eventtime*/)
{
    // Get core usage stats
    const double ptime = processTime();
    const double pdiff = ptime - lastProcessTime_;
    lastProcessTime_ = ptime;
    if (pdiff > 0.)
        totalProcessTime_ += pdiff;
    // Upstream os.getloadavg()[0] — 1-minute load average.  Read
    // /proc/loadavg (same source SystemStatsProvider uses); getloadavg()
    // needs <sys/loadavg.h> which is not always installed.
    {
        std::ifstream loadavg("/proc/loadavg");
        double load = 0.;
        if (loadavg >> load)
            lastLoadAvg_ = load;
    }
    std::string msg = std::format("sysload={:.2f} cputime={:.3f}",
                                  lastLoadAvg_, totalProcessTime_);
    // Get available system memory
    if (memFile_.is_open()) {
        memFile_.clear();
        memFile_.seekg(0);
        std::string line;
        while (std::getline(memFile_, line)) {
            if (line.rfind("MemAvailable:", 0) == 0) {
                // "MemAvailable:   123456 kB"
                try {
                    const auto pos = line.find_first_of("0123456789");
                    if (pos != std::string::npos)
                        lastMemAvail_ =
                            std::stoll(line.substr(pos));
                }
                catch (...) {
                }
                msg += std::format(" memavail={}", lastMemAvail_);
                break;
            }
        }
    }
    return {false, msg};
}

StatusMap PrinterSysStats::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["sysload"] = statusDouble(lastLoadAvg_);
    out.items["cputime"] = statusDouble(totalProcessTime_);
    out.items["memavail"] = statusInt(lastMemAvail_);
    return out;
}

// ---------------------------------------------------------------------------
// PrinterStats
// ---------------------------------------------------------------------------

PrinterStats::PrinterStats(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(printer_->reactor())
{
    statsTimer_ = reactor_.registerTimer(
        [this](double eventtime) { return generateStats(eventtime); });
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
}

void PrinterStats::handleReady()
{
    // Upstream: stats_cb = [o.stats for n, o in lookup_objects()
    //                        if hasattr(o, 'stats')]
    // Every PrinterObject exposes stats() (default {false, ""}), which is
    // equivalent to upstream objects lacking the method.
    statsObjects_.clear();
    for (auto& [name, obj] : printer_->lookupObjects())
        // Upstream `hasattr(o, 'stats')` is False for the None entries
        // side-effect-only modules leave in objects.
        if (obj)
            statsObjects_.push_back(obj);
    // Upstream only starts the stats timer when no debugoutput file was
    // requested (start_args['debugoutput'] is None).
    if (!printer_->startArgs().debugoutput.has_value())
        reactor_.updateTimer(statsTimer_, Reactor::NOW);
}

double PrinterStats::generateStats(double eventtime)
{
    auto guard = reactor_.assertNoPause();
    bool anyAvailable = false;
    std::string statsStr;
    for (auto& obj : statsObjects_) {
        auto [available, msg] = obj->stats(eventtime);
        if (available)
            anyAvailable = true;
        if (!msg.empty()) {
            if (!statsStr.empty())
                statsStr += ' ';
            statsStr += msg;
        }
    }
    if (anyAvailable)
        printer_->log(std::format("Stats {:.1f}: {}\n", eventtime,
                                  statsStr));
    return eventtime + 1.;
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerStatisticsModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "statistics", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            Printer* printer = config.getPrinter();
            // Upstream load_config: add_object('system_stats', ...) then
            // return PrinterStats as the 'statistics' object.
            printer->addObject(
                "system_stats",
                std::make_shared<PrinterSysStats>(config));
            return std::make_shared<PrinterStats>(config);
        });
}

} // namespace tether::klipper::host
