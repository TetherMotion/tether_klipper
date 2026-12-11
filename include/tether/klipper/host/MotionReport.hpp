#ifndef TETHER_KLIPPER_HOST_MOTION_REPORT_HPP
#define TETHER_KLIPPER_HOST_MOTION_REPORT_HPP

// motion_report — port of upstream klippy/extras/motion_report.py
// (pinned Klipper commit).
//
// The upstream module serves stepper/trapq dumps through bulk_sensor
// BatchBulkHelper mux endpoints (motion_report/dump_stepper,
// motion_report/dump_trapq).  Both are registered here; processBatch()
// remains public for tests.

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Printer.hpp" // EventArgs
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/PrinterStepper.hpp" // StepperRegistrar
#include "tether/klipper/motion/StepCompress.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
#include "tether/klipper/host/Kinematics.hpp" // Coord

namespace tether::klipper::motion {
class MotionQueuing;
}

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;

/// Objects that expose a trapq for motion_report (upstream
/// extruder.get_trapq() / manual_stepper.get_trapq()).
class TrapqProvider {
public:
    virtual ~TrapqProvider() = default;
    virtual motion::TrapQ* getTrapq() = 0;
};

/// Upstream NEVER_TIME.
inline constexpr double kMotionReportNeverTime = 9999999999999999.;
/// Upstream STATUS_REFRESH_TIME.
inline constexpr double kMotionReportStatusRefreshTime = 0.250;

/// Upstream DumpStepper — stepcompress history extraction.
class DumpStepper {
public:
    DumpStepper(Printer* printer, MCUStepper* mcuStepper);

    /// Upstream get_step_queue -> (records, batches).
    std::pair<std::vector<motion::PullHistorySteps>,
              std::vector<std::vector<motion::PullHistorySteps>>>
    getStepQueue(uint64_t startClock, uint64_t endClock);
    void logSteps(const std::vector<motion::PullHistorySteps>& data);
    /// Upstream _process_batch.
    StatusValue processBatch(double eventtime);

    MCUStepper* mcuStepper() const { return mcuStepper_; }

private:
    /// BatchBulkHelper batch_cb adapter (upstream _process_batch).
    Task<StatusMap> batchTask(double eventtime);

    Printer* printer_ = nullptr;
    MCUStepper* mcuStepper_ = nullptr;
    uint64_t lastBatchClock_ = 0;
    std::unique_ptr<BatchBulkHelper> batchBulk_;
};

/// Upstream DumpTrapQ — trapq history extraction.
class DumpTrapQ {
public:
    DumpTrapQ(Printer* printer, const std::string& name, motion::TrapQ* trapq);

    /// Upstream extract_trapq -> (records, batches).
    std::pair<std::vector<motion::PullMove>,
              std::vector<std::vector<motion::PullMove>>>
    extractTrapq(double startTime, double endTime);
    void logTrapq(const std::vector<motion::PullMove>& data);
    /// Upstream get_trapq_position -> (pos xyz, velocity) or nullopt.
    std::pair<std::optional<Coord>, std::optional<double>>
    getTrapqPosition(double printTime);
    /// Upstream _process_batch.
    StatusValue processBatch(double eventtime);

    const std::string& name() const { return name_; }
    motion::TrapQ* trapq() const { return trapq_; }

private:
    /// BatchBulkHelper batch_cb adapter (upstream _process_batch).
    Task<StatusMap> batchTask(double eventtime);

    Printer* printer_ = nullptr;
    std::string name_;
    motion::TrapQ* trapq_ = nullptr;
    /// Upstream batch_bulk.
    std::unique_ptr<BatchBulkHelper> batchBulk_;
    /// Upstream last_batch_msg — last emitted trapq row (10 elements,
    /// initialized to zeros like upstream `[0., 0.] + [0.]*8`).
    std::vector<double> lastBatchMsg_ = std::vector<double>(10, 0.0);
    motion::MotionQueuing* motionQueuing_ = nullptr;
};

class PrinterMotionReport : public PrinterObject, public StepperRegistrar {
public:
    explicit PrinterMotionReport(ConfigWrapper& config);

    void registerStepper(ConfigWrapper& config,
                         MCUStepper* stepper) override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Test/inspection access.
    const std::map<std::string, std::unique_ptr<DumpStepper>>& steppers()
        const
    {
        return steppers_;
    }
    const std::map<std::string, std::unique_ptr<DumpTrapQ>>& dtrapqs()
        const
    {
        return dtrapqs_;
    }
    /// Upstream _dump_shutdown (exposed for tests).
    void dumpShutdown(const std::vector<DumpStepper*>& dsteppers,
                      double shutdownTime, double duration = 0.100);

private:
    void onConnect();
    void handleAnalyzeShutdown(const EventArgs& args);

    Printer* printer_ = nullptr;
    std::map<std::string, std::unique_ptr<DumpStepper>> steppers_;
    std::map<std::string, std::unique_ptr<DumpTrapQ>> dtrapqs_;
    double nextStatusTime_ = 0.;
    StatusMap lastStatus_;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MOTION_REPORT_HPP
