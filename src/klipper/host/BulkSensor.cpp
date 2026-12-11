// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file BulkSensor.cpp
 * @brief Port of klippy/extras/bulk_sensor.py (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb).
 */

#include "tether/klipper/host/BulkSensor.hpp"

#include <cmath>
#include <cstdio>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Webhooks.hpp"

namespace tether::klipper::host {

namespace {

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

int64_t intField(const ResponseParams& params, const std::string& name,
                 int64_t def = 0)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return def;
    if (const auto* v = std::get_if<int64_t>(&it->second.data))
        return *v;
    if (const auto* v = std::get_if<double>(&it->second.data))
        return static_cast<int64_t>(*v);
    return def;
}

const std::string& bytesField(const ResponseParams& params,
                              const std::string& name)
{
    static const std::string empty;
    auto it = params.items.find(name);
    if (it == params.items.end())
        return empty;
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return empty;
}

uint16_t u16(int64_t v) { return static_cast<uint16_t>(v & 0xffff); }

/// Signed 16-bit difference like upstream `(a - b) & 0xffff` followed by
/// `diff -= (diff & 0x8000) << 1` in pull_samples.
int32_t seqDiff(int64_t cur, int64_t last)
{
    int64_t diff = (cur - last) & 0xffff;
    diff -= (diff & 0x8000) << 1;
    return static_cast<int32_t>(diff);
}

} // namespace

// ---------------------------------------------------------------------------
// ClockSyncRegression
// ---------------------------------------------------------------------------

void ClockSyncRegression::reset(double mcuClock, double chipClock)
{
    mcuClockAvg_ = lastMcuClock_ = mcuClock;
    chipClockAvg_ = chipClock;
    mcuClockVariance_ = chipClockCovariance_ = 0.;
    lastChipClock_ = lastExpMcuClock_ = 0.;
}

void ClockSyncRegression::update(double mcuClock, double chipClock)
{
    const double decay = decay_;
    const double diffMcu = mcuClock - mcuClockAvg_;
    mcuClockAvg_ += decay * diffMcu;
    mcuClockVariance_ =
        (1. - decay) * (mcuClockVariance_ + diffMcu * diffMcu * decay);
    const double diffChip = chipClock - chipClockAvg_;
    chipClockAvg_ += decay * diffChip;
    chipClockCovariance_ =
        (1. - decay) * (chipClockCovariance_ +
                        diffMcu * diffChip * decay);
}

void ClockSyncRegression::setLastChipClock(double chipClock)
{
    auto [baseMcu, baseChip, invCfreq] = getClockTranslation();
    lastChipClock_ = chipClock;
    lastExpMcuClock_ = baseMcu + (chipClock - baseChip) * invCfreq;
}

std::tuple<double, double, double>
ClockSyncRegression::getClockTranslation() const
{
    const double invChipFreq = mcuClockVariance_ / chipClockCovariance_;
    if (!lastChipClock_)
        return {mcuClockAvg_, chipClockAvg_, invChipFreq};
    const double sChipClock = lastChipClock_ + chipClockSmooth_;
    const double scdiff = sChipClock - chipClockAvg_;
    const double sMcuClock = mcuClockAvg_ + scdiff * invChipFreq;
    const double mdiff = sMcuClock - lastExpMcuClock_;
    const double sInvChipFreq = mdiff / chipClockSmooth_;
    return {lastExpMcuClock_, lastChipClock_, sInvChipFreq};
}

std::tuple<double, double, double>
ClockSyncRegression::getTimeTranslation() const
{
    auto [baseMcu, baseChip, invCfreq] = getClockTranslation();
    const double baseTime = mcu_->clockToPrintTime(
        static_cast<int64_t>(baseMcu));
    const double invFreq =
        mcu_->clockToPrintTime(static_cast<int64_t>(baseMcu + invCfreq)) -
        baseTime;
    return {baseTime, baseChip, invFreq};
}

// ---------------------------------------------------------------------------
// BulkDataQueue
// ---------------------------------------------------------------------------

BulkDataQueue::BulkDataQueue(Mcu& mcu, const std::string& msgFmt,
                             std::optional<uint8_t> oid)
{
    responseHandle_ = mcu.registerSerialResponse(
        [this](const ResponseParams& params) { handleData(params); },
        msgFmt, oid);
}

void BulkDataQueue::handleData(const ResponseParams& params)
{
    // StatusValue is move-only: deep-copy like upstream appending the
    // decoded params dict.
    rawSamples_.push_back(cloneStatusMap(params));
}

std::vector<ResponseParams> BulkDataQueue::pullQueue()
{
    std::vector<ResponseParams> out;
    out.swap(rawSamples_);
    return out;
}

void BulkDataQueue::clearQueue() { (void)pullQueue(); }

// ---------------------------------------------------------------------------
// FixedFreqReader
// ---------------------------------------------------------------------------

FixedFreqReader::FixedFreqReader(Mcu& mcu, double chipClockSmooth,
                                 size_t bytesPerSample, UnpackFunc unpack)
    : mcu_(&mcu)
    , clockSync_(mcu, chipClockSmooth)
    , bytesPerSample_(bytesPerSample)
    , unpack_(std::move(unpack))
{
    samplesPerBlock_ = kMaxBulkMsgSize / bytesPerSample_;
    if (bytesPerSample_ == 0 || samplesPerBlock_ == 0)
        throw ConfigError("invalid bulk sample size");
    maxQueryDuration_ = int64_t{1} << 31;
}

void FixedFreqReader::setupQueryCommand(const std::string& msgFormat,
                                        int oid, uint32_t cq)
{
    oid_ = oid;
    queryStatusCmd_ = mcu_->lookupQueryCommand(
        msgFormat, kSensorBulkStatusFmt, static_cast<uint8_t>(oid), cq);
    bulkQueue_ = std::make_unique<BulkDataQueue>(*mcu_, kSensorBulkFmt,
                                                 static_cast<uint8_t>(oid));
}

Task<void> FixedFreqReader::updateClock(bool isReset)
{
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{pi(oid_)};
    const ResponseParams params =
        co_await queryStatusCmd_->send(args);
    const int64_t mcuClock =
        mcu_->clock32ToClock64(intField(params, "clock"));
    int64_t seqDiffV =
        (intField(params, "next_sequence") - lastSequence_) & 0xffff;
    lastSequence_ = u16(lastSequence_ + seqDiffV);
    const int64_t buffered = intField(params, "buffered");
    int64_t poDiff =
        (intField(params, "possible_overflows") - lastOverflows_) & 0xffff;
    lastOverflows_ = u16(lastOverflows_ + poDiff);
    const int64_t duration = intField(params, "query_ticks");
    if (duration > maxQueryDuration_) {
        maxQueryDuration_ =
            std::max<int64_t>(2 * maxQueryDuration_,
                              mcu_->secondsToClock(0.000005));
        co_return;
    }
    maxQueryDuration_ = 2 * duration;
    const double msgCount = static_cast<double>(
                                lastSequence_ * samplesPerBlock_) +
                            buffered / static_cast<double>(bytesPerSample_);
    const double chipClock = msgCount + 1.;
    const double avgMcuClock =
        static_cast<double>(mcuClock) + duration / 2.;
    if (isReset)
        clockSync_.reset(avgMcuClock, chipClock);
    else
        clockSync_.update(avgMcuClock, chipClock);
}

Task<void> FixedFreqReader::noteStart()
{
    lastSequence_ = 0;
    lastOverflows_ = 0;
    bulkQueue_->clearQueue();
    maxQueryDuration_ = int64_t{1} << 31;
    co_await updateClock(true);
    maxQueryDuration_ = int64_t{1} << 31;
}

void FixedFreqReader::noteEnd() { bulkQueue_->clearQueue(); }

Task<std::vector<BulkSample>> FixedFreqReader::pullSamples()
{
    co_await updateClock();
    std::vector<ResponseParams> rawSamples = bulkQueue_->pullQueue();
    std::vector<BulkSample> samples;
    if (rawSamples.empty())
        co_return samples;

    const auto [timeBase, chipBase, invFreq] =
        clockSync_.getTimeTranslation();
    size_t count = 0;
    int64_t lastSeq = lastSequence_;
    int64_t seq = 0;
    size_t lastI = 0;
    const size_t total = rawSamples.size() * samplesPerBlock_;
    samples.resize(total);
    for (const auto& params : rawSamples) {
        const int32_t diff = seqDiff(intField(params, "sequence"),
                                     lastSeq);
        seq = lastSeq + diff;
        const double msgCdiff =
            static_cast<double>(seq) * samplesPerBlock_ - chipBase;
        const std::string& data = bytesField(params, "data");
        const size_t n = data.size() / bytesPerSample_;
        for (size_t i = 0; i < n; ++i) {
            const double ptime =
                timeBase + (msgCdiff + static_cast<double>(i)) * invFreq;
            BulkSample& s = samples[count++];
            s.time = ptime;
            s.values = unpack_(
                reinterpret_cast<const uint8_t*>(data.data()) +
                i * bytesPerSample_);
            lastI = i;
        }
    }
    clockSync_.setLastChipClock(
        static_cast<double>(seq) * samplesPerBlock_ +
        static_cast<double>(lastI));
    samples.resize(count);
    co_return samples;
}

// ---------------------------------------------------------------------------
// BatchBulkHelper
// ---------------------------------------------------------------------------

BatchBulkHelper::BatchBulkHelper(Printer& printer, BatchCallback batchCb,
                                 TaskCallback startCb, TaskCallback stopCb,
                                 double batchInterval)
    : printer_(&printer)
    , batchCb_(std::move(batchCb))
    , startCb_(std::move(startCb))
    , stopCb_(std::move(stopCb))
    , batchInterval_(batchInterval)
{
}

BatchBulkHelper::~BatchBulkHelper()
{
    if (batchTimer_ && printer_)
        printer_->reactor().unregisterTimer(batchTimer_);
    // Drop pending tasks: they reference member callbacks.
    pendingTasks_.clear();
}

void BatchBulkHelper::addClient(ClientCallback cb)
{
    auto entry = std::make_shared<ClientEntry>();
    entry->cb = std::move(cb);
    clientCbs_.push_back(std::move(entry));
    start();
}

void BatchBulkHelper::addMuxEndpoint(
    const std::string& path, const std::string& key,
    const std::optional<std::string>& value, StatusMap webhooksStartResp)
{
    webhooksStartResp_ = std::move(webhooksStartResp);
    // Upstream: self.printer.lookup_object('webhooks') — raises
    // config_error when absent.
    auto whObj = printer_->lookupObject("webhooks");
    auto* wh = dynamic_cast<Webhooks*>(whObj.get());
    if (!wh)
        throw ConfigError("webhooks object has unexpected type");
    wh->registerMuxEndpoint(path, key, value,
                            [this](WebRequest& req) { addApiClient(req); });
}

void BatchBulkHelper::addApiClient(WebRequest& req)
{
    // Upstream BatchWebhooksClient: template defaults to {}, each batch
    // sends {**template, 'params': msg} on the client connection.
    auto client = req.client();
    static const StatusMap kEmptyTemplate;
    auto templ = std::make_shared<StatusMap>(
        cloneStatusMap(req.getDict("response_template", &kEmptyTemplate)));
    addClient([client, templ](const StatusMap& msg) {
        if (client->isClosed())
            return false;
        StatusMap tmp = cloneStatusMap(*templ);
        tmp.items["params"] = statusObject(cloneStatusMap(msg));
        client->send(tmp);
        return true;
    });
    req.send(statusObject(cloneStatusMap(webhooksStartResp_)));
}

void BatchBulkHelper::start()
{
    if (isStarted_)
        return;
    isStarted_ = true;
    pendingTasks_.push_back(runTaskCb(startCb_, "start"));
    Reactor& reactor = printer_->reactor();
    const double waketime = reactor.monotonic() + batchInterval_;
    batchTimer_ = reactor.registerTimer(
        [this](double eventtime) { return processBatch(eventtime); },
        waketime); // (processBatch already returns next waketime)
}

void BatchBulkHelper::stop()
{
    clientCbs_.clear();
    printer_->reactor().unregisterTimer(batchTimer_);
    batchTimer_ = TimerHandle{};
    if (!isStarted_)
        return;
    pendingTasks_.push_back(runTaskCb(stopCb_, "stop"));
    isStarted_ = false;
    if (!clientCbs_.empty()) {
        // New client started while in process of stopping
        start();
    }
}

Task<void> BatchBulkHelper::runTaskCb(TaskCallback& cb, const char* what)
{
    if (!cb)
        co_return;
    try {
        co_await cb();
    } catch (const std::exception& e) {
        // Upstream catches printer.command_error, logs, and continues.
        printer_->log(std::string("BatchBulkHelper ") + what +
                      " callback error: " + e.what());
    }
    co_return;
}

double BatchBulkHelper::processBatch(double eventtime)
{
    if (batchInFlight_)
        return eventtime + batchInterval_;
    batchInFlight_ = true;
    pendingTasks_.push_back(runBatch(eventtime));
    return eventtime + batchInterval_;
}

Task<void> BatchBulkHelper::runBatch(double eventtime)
{
    (void)eventtime;
    StatusMap msg;
    try {
        msg = co_await batchCb_(eventtime);
    } catch (const std::exception& e) {
        printer_->log(std::string("BatchBulkHelper batch callback error: ") +
                      e.what());
        batchInFlight_ = false;
        stop();
        co_return;
    }
    batchInFlight_ = false;
    if (msg.items.empty())
        co_return;
    auto clients = clientCbs_;
    for (auto& entry : clients) {
        bool keep = true;
        try {
            keep = entry->cb(msg);
        } catch (const std::exception& e) {
            printer_->log(std::string(
                              "BatchBulkHelper client callback error: ") +
                          e.what());
        }
        if (!keep) {
            auto it = std::find(clientCbs_.begin(), clientCbs_.end(), entry);
            if (it != clientCbs_.end())
                clientCbs_.erase(it);
            if (clientCbs_.empty()) {
                stop();
                co_return;
            }
        }
    }
    co_return;
}

} // namespace tether::klipper::host
