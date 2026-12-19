#pragma once

/**
 * @file Statistics.hpp
 * @brief Master statistics — port of klippy/extras/statistics.py
 *
 * Upstream load_config registers two objects:
 *   - 'system_stats' (PrinterSysStats): sysload/cputime/memavail status
 *   - 'statistics'   (PrinterStats):   1 Hz stats aggregator that calls
 *     every printer object's stats() callback and logs the joined result.
 */

#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class ModuleRegistry;
class Printer;

/// Upstream statistics.PrinterSysStats — registered as the 'system_stats'
/// printer object by the `statistics` module's load_config.
class PrinterSysStats : public PrinterObject {
public:
    explicit PrinterSysStats(ConfigWrapper& config);

    std::pair<bool, std::string> stats(double eventtime) override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    void disconnect();

    Printer* printer_ = nullptr;
    double lastProcessTime_ = 0.;
    double totalProcessTime_ = 0.;
    double lastLoadAvg_ = 0.;
    int64_t lastMemAvail_ = 0;
    std::ifstream memFile_;
};

/// Upstream statistics.PrinterStats — the 'statistics' printer object.
class PrinterStats : public PrinterObject {
public:
    explicit PrinterStats(ConfigWrapper& config);

private:
    void handleReady();
    /// Upstream generate_stats — reactor timer callback (returns next
    /// waketime).
    double generateStats(double eventtime);

    Printer* printer_ = nullptr;
    Reactor& reactor_;
    TimerHandle statsTimer_;
    /// Upstream stats_cb: bound stats() methods of every printer object
    /// collected at klippy:ready.  shared_ptr keeps the objects alive for
    /// the lifetime of this module (printer owns them anyway).
    std::vector<std::shared_ptr<PrinterObject>> statsObjects_;
};

/// Register the 'statistics' module (upstream load_config).
void registerStatisticsModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
