#ifndef TETHER_KLIPPER_HOST_BULK_SENSOR_HPP
#define TETHER_KLIPPER_HOST_BULK_SENSOR_HPP

// BulkSensor — port of upstream klippy/extras/bulk_sensor.py (pinned
// Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb):
//   - ClockSyncRegression: linear-regression chip<->MCU clock tracking.
//   - BulkDataQueue: collects sensor_bulk_data responses.
//   - FixedFreqReader: timestamp reconstruction for fixed-rate sensors.
//   - BatchBulkHelper: periodic batch fan-out to measurement clients.
//
// Upstream differences (reactor is single-threaded here, so the
// threading.Lock in BulkDataQueue is unnecessary):
//   - pullSamples()/noteStart() are coroutines because the MCU status
//     query is asynchronous (McuQueryCommand::send -> Task).
//   - The webhooks mux endpoint (add_mux_endpoint) is not ported — the
//     host2 webhooks object does not exist yet (same gap as
//     motion_report).

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <algorithm>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class Mcu;
class Printer;
class WebRequest;

/// Upstream SENSOR_BULK_FMT.
inline constexpr const char* kSensorBulkFmt =
    "sensor_bulk_data oid=%c sequence=%hu data=%*s";
/// Upstream SENSOR_BULK_STATUS response format.
inline constexpr const char* kSensorBulkStatusFmt =
    "sensor_bulk_status oid=%c clock=%u query_ticks=%u"
    " next_sequence=%hu buffered=%u possible_overflows=%hu";
/// Upstream MAX_BULK_MSG_SIZE.
inline constexpr size_t kMaxBulkMsgSize = 51;
/// Upstream BATCH_INTERVAL.
inline constexpr double kBatchInterval = 0.500;

///
/// Upstream ClockSyncRegression — linear regression between MCU clock
/// and the sensor's sample counter ("chip clock").
///
class ClockSyncRegression {
public:
    ClockSyncRegression(Mcu& mcu, double chipClockSmooth,
                        double decay = 1. / 20.)
        : mcu_(&mcu), chipClockSmooth_(chipClockSmooth), decay_(decay) {}

    void reset(double mcuClock, double chipClock);
    void update(double mcuClock, double chipClock);
    void setLastChipClock(double chipClock);
    /// Returns (base_mcu_clock, base_chip_clock, inv_chip_freq).
    std::tuple<double, double, double> getClockTranslation() const;
    /// Returns (base_time, base_chip_clock, inv_freq_seconds).
    std::tuple<double, double, double> getTimeTranslation() const;

private:
    Mcu* mcu_;
    double chipClockSmooth_;
    double decay_;
    double lastChipClock_ = 0., lastExpMcuClock_ = 0.;
    double lastMcuClock_ = 0.;
    double mcuClockAvg_ = 0., mcuClockVariance_ = 0.;
    double chipClockAvg_ = 0., chipClockCovariance_ = 0.;
};

///
/// Upstream BulkDataQueue — stores raw sensor_bulk_data responses.
/// Single-reactor-threaded: no lock needed (upstream lock protected a
/// webhooks background thread that does not exist here).
///
class BulkDataQueue {
public:
    explicit BulkDataQueue(Mcu& mcu, const std::string& msgFmt =
                           kSensorBulkFmt,
                           std::optional<uint8_t> oid = std::nullopt);

    /// Upstream _handle_data.
    void handleData(const ResponseParams& params);
    std::vector<ResponseParams> pullQueue();
    void clearQueue();

private:
    std::shared_ptr<AsyncResponseHandle> responseHandle_;
    std::vector<ResponseParams> rawSamples_;
};

///
/// One decoded bulk sample: (time, unpacked values...).
///
struct BulkSample {
    double time = 0.;
    std::vector<int64_t> values;
};

///
/// Upstream FixedFreqReader.  `unpack` decodes one sample's raw bytes
/// into integer values (upstream struct.unpack(fmt) equivalent).
///
class FixedFreqReader {
public:
    using UnpackFunc =
        std::function<std::vector<int64_t>(const uint8_t* data)>;

    FixedFreqReader(Mcu& mcu, double chipClockSmooth, size_t bytesPerSample,
                    UnpackFunc unpack);

    /// Upstream setup_query_command(msgformat, oid, cq).
    void setupQueryCommand(const std::string& msgFormat, int oid,
                           uint32_t cq);

    int getLastOverflows() const { return lastOverflows_; }
    size_t samplesPerBlock() const { return samplesPerBlock_; }
    size_t bytesPerSample() const { return bytesPerSample_; }

    /// Upstream note_start — coroutine (performs the reset clock query).
    Task<void> noteStart();
    /// Upstream note_end.
    void noteEnd();

    /// Upstream pull_samples — coroutine (clock query + decode).
    /// Returns an empty vector when no samples arrived.
    Task<std::vector<BulkSample>> pullSamples();

private:
    /// Upstream _update_clock.
    Task<void> updateClock(bool isReset = false);
    void clearDurationFilter() { maxQueryDuration_ = int64_t{1} << 31; }

    Mcu* mcu_;
    ClockSyncRegression clockSync_;
    size_t bytesPerSample_;
    size_t samplesPerBlock_;
    uint16_t lastSequence_ = 0;
    int64_t maxQueryDuration_ = 0;
    int lastOverflows_ = 0;
    std::unique_ptr<BulkDataQueue> bulkQueue_;
    std::optional<McuQueryCommand> queryStatusCmd_;
    int oid_ = 0;
    UnpackFunc unpack_;
};

///
/// Upstream BatchBulkHelper.  Callbacks:
///   batchCb(eventtime) -> Task<StatusMap> (empty map = no data this
///                        batch); may throw (logged + helper stops,
///                        matching upstream _proc_batch).  The batch runs
///                        as a reactor coroutine so MCU queries inside it
///                        can be awaited; batches never overlap.
///   clientCb(msg) -> bool (false unregisters the client).
/// startCb/stopCb are reactor Tasks scheduled by the helper; errors are
/// logged (upstream catches printer.command_error and continues).
///
class BatchBulkHelper {
public:
    using BatchCallback =
        std::function<Task<StatusMap>(double eventtime)>;
    using ClientCallback = std::function<bool(const StatusMap& msg)>;
    using TaskCallback = std::function<Task<void>()>;

    BatchBulkHelper(Printer& printer, BatchCallback batchCb,
                    TaskCallback startCb = {}, TaskCallback stopCb = {},
                    double batchInterval = kBatchInterval);

    /// Upstream add_client.
    void addClient(ClientCallback cb);
    /**
     * Upstream add_mux_endpoint + _add_api_client (BatchWebhooksClient):
     * registers `path`/`key`=`value` on the 'webhooks' object; each
     * matching request adds a client that receives
     * `{**response_template, 'params': batch_msg}` notifications and
     * replies with `webhooksStartResp`.
     */
    void addMuxEndpoint(const std::string& path, const std::string& key,
                        const std::optional<std::string>& value,
                        StatusMap webhooksStartResp);
    bool isStarted() const { return isStarted_; }

private:
    void start();
    void stop();
    /// Upstream _proc_batch — timer entry point; launches runBatch.
    double processBatch(double eventtime);
    /// Coroutine form of _proc_batch: awaits batchCb then fans out to
    /// clients (upstream does this synchronously).
    Task<void> runBatch(double eventtime);
    /// Drives a start/stop callback task; logs errors like upstream's
    /// command_error handler.
    Task<void> runTaskCb(TaskCallback& cb, const char* what);

    /// Upstream _add_api_client.
    void addApiClient(WebRequest& req);
    /// Upstream webhooks_start_resp (set by add_mux_endpoint).
    StatusMap webhooksStartResp_;

    Printer* printer_;
    BatchCallback batchCb_;
    TaskCallback startCb_;
    TaskCallback stopCb_;
    double batchInterval_;
    bool isStarted_ = false;
    TimerHandle batchTimer_;
    /// Clients are shared_ptr'd so processBatch can unregister by identity
    /// (upstream removes the exact callback object from client_cbs).
    struct ClientEntry {
        ClientCallback cb;
    };
    std::vector<std::shared_ptr<ClientEntry>> clientCbs_;
    /// Keeps fire-and-forget batch/start/stop tasks alive.
    std::vector<Task<void>> pendingTasks_;
    /// True while a runBatch coroutine is in flight.
    bool batchInFlight_ = false;

public:
    ~BatchBulkHelper();
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_BULK_SENSOR_HPP
