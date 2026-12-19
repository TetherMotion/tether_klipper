// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file AccelSensors.cpp
 * @brief Host port of upstream accelerometer drivers (pinned Klipper
 *        commit ce7002bedf37e938bb483572949f3703ac6476cb):
 *        adxl345.py, bmi160.py, icm20948.py, lis2dw.py, lis3dh.py,
 *        mpu9250.py.
 */

#include "tether/klipper/host/AccelSensors.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <format>
#include <fstream>
#include <map>
#include <stdexcept>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"

namespace tether::klipper::host {
namespace {

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

const std::string& respBytes(const ResponseParams& params)
{
    static const std::string empty;
    auto it = params.items.find("response");
    if (it == params.items.end())
        return empty;
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return empty;
}

uint8_t respByte(const ResponseParams& params, size_t idx)
{
    const std::string& r = respBytes(params);
    return idx < r.size() ? static_cast<uint8_t>(r[idx]) : 0;
}

/// Upstream per-driver bulk dump endpoint:
/// batch_bulk.add_mux_endpoint(path, "sensor", self.name, {'header': hdr})
/// with hdr = ('time', 'x_acceleration', 'y_acceleration',
/// 'z_acceleration').
void addAccelDumpEndpoint(AccelChipBase& base, const std::string& path)
{
    StatusList header;
    header.items.push_back(statusString("time"));
    header.items.push_back(statusString("x_acceleration"));
    header.items.push_back(statusString("y_acceleration"));
    header.items.push_back(statusString("z_acceleration"));
    StatusMap apiResp;
    apiResp.items["header"] = statusArray(std::move(header));
    base.batchBulk->addMuxEndpoint(path, "sensor", base.name,
                                   std::move(apiResp));
}

/// Python round(x, n) — round-half-even via nearbyint.
double pyRound(double v, int digits)
{
    static const double pow10[] = {1., 10., 100., 1000., 10000.,
                                   100000., 1000000.};
    const double p = pow10[std::clamp(digits, 0, 6)];
    return std::nearbyint(v * p) / p;
}

/// Split a section name into tokens (upstream str.split()).
std::vector<std::string> splitName(const std::string& name)
{
    std::vector<std::string> out;
    size_t pos = 0;
    while (pos <= name.size()) {
        size_t sp = name.find(' ', pos);
        std::string tok = name.substr(
            pos, sp == std::string::npos ? std::string::npos : sp - pos);
        if (!tok.empty())
            out.push_back(tok);
        if (sp == std::string::npos)
            break;
        pos = sp + 1;
    }
    return out;
}

std::string lastNameToken(const std::string& section)
{
    auto parts = splitName(section);
    return parts.empty() ? section : parts.back();
}

/// Upstream time.strftime("%Y%m%d_%H%M%S").
std::string timestampName()
{
    std::time_t t = std::time(nullptr);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
    return buf;
}

/// gcmd.get(name, parser=int(x,0), minval, maxval) equivalent.
int64_t gcmdIntBase0(GcodeCommand& gcmd, const std::string& name,
                     int64_t minval, int64_t maxval)
{
    const std::string raw = gcmd.get(name);
    int64_t v = 0;
    try {
        size_t used = 0;
        v = std::stoll(raw, &used, 0);
        if (used != raw.size())
            throw std::invalid_argument("trailing chars");
    } catch (const std::exception&) {
        throw CommandError("Invalid value for '" + name + "': '" + raw + "'");
    }
    if (v < minval || v > maxval)
        throw CommandError("Value for '" + name + "' out of range");
    return v;
}

// -- Unpack helpers (struct.unpack equivalents) ---------------------------

int16_t ld16(const uint8_t* p)
{
    return static_cast<int16_t>(p[0] | (p[1] << 8));
}
int16_t bd16(const uint8_t* p)
{
    return static_cast<int16_t>((p[0] << 8) | p[1]);
}

std::vector<int64_t> unpackAdxl345(const uint8_t* d)
{
    return {d[0], d[1], d[2], d[3], d[4]};
}
std::vector<int64_t> unpackLe3(const uint8_t* d)
{
    return {ld16(d), ld16(d + 2), ld16(d + 4)};
}
std::vector<int64_t> unpackBe3(const uint8_t* d)
{
    return {bd16(d), bd16(d + 2), bd16(d + 4)};
}

// -- StatusValue list access for AccelQueryHelper -------------------------

const StatusList* asList(const StatusValue& v)
{
    if (const auto* p =
            std::get_if<std::unique_ptr<StatusList>>(&v.data))
        return p->get();
    return nullptr;
}

double asDouble(const StatusValue& v, double def = 0.)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    return def;
}

/// Encode decoded samples into the upstream batch msg dict.
StatusMap encodeBatchMsg(const std::vector<AccelSample>& samples,
                         int errors, int overflows)
{
    StatusList rows;
    rows.items.reserve(samples.size());
    for (const auto& s : samples) {
        StatusList row;
        row.items.push_back(statusDouble(s.time));
        row.items.push_back(statusDouble(s.x));
        row.items.push_back(statusDouble(s.y));
        row.items.push_back(statusDouble(s.z));
        rows.items.push_back(StatusValue(std::move(row)));
    }
    StatusMap msg;
    msg.items["data"] = StatusValue(std::move(rows));
    msg.items["errors"] = statusInt(errors);
    msg.items["overflows"] = statusInt(overflows);
    return msg;
}

/// Look up a printer object and dynamic_cast; nullptr when absent.
template<typename T>
T* lookupObj(Printer& printer, const std::string& name)
{
    auto obj = printer.lookupObject(name, nullptr);
    return obj ? dynamic_cast<T*>(obj.get()) : nullptr;
}

/// Durable copy of a live gcode command for reactor Tasks
/// (same helper as BedLeveling.cpp).
std::shared_ptr<GcodeCommand> durableGcmd(GcodeDispatch& gcode,
                                          GcodeCommand& gcmd)
{
    return gcode.createGcodeCommand(gcmd.command(), gcmd.commandLine(),
                                    gcmd.params());
}

/// Map async command failure onto the synchronous-dispatcher error path
/// (same mapping as BedLeveling.cpp's runGuarded/reportAsyncCommandError).
void reportAsyncCommandError(Printer& printer, GcodeDispatch& gcode,
                             const std::string& msg)
{
    printer.log(msg);
    gcode.respondInfo(msg, false);
    gcode.respondRaw("!! " + msg);
    printer.sendEvent("gcode:command_error");
}

Task<void> runGuardedAccel(Task<void> task, Printer& printer,
                           GcodeDispatch& gcode)
{
    try {
        co_await task;
    } catch (const CommandError& e) {
        reportAsyncCommandError(printer, gcode, e.what());
    } catch (const std::exception& e) {
        printer.log(std::string("Internal error on async accelerometer "
                                "command: ") + e.what());
        printer.invokeShutdown("Internal error on async accelerometer "
                               "command");
        reportAsyncCommandError(printer, gcode, e.what());
    }
    co_return;
}

} // namespace

// ---------------------------------------------------------------------------
// read_axes_map (adxl345.read_axes_map)
// ---------------------------------------------------------------------------

AccelAxesMap readAccelAxesMap(ConfigWrapper& config, double scaleX,
                              double scaleY, double scaleZ)
{
    struct Entry {
        const char* key;
        int pos;
        double scale;
    };
    static const Entry kMap[] = {
        {"x", 0, 0.}, {"y", 1, 0.}, {"z", 2, 0.},
        {"-x", 0, 0.}, {"-y", 1, 0.}, {"-z", 2, 0.},
    };
    auto axes = config.getListOr(
        "axes_map", std::vector<std::string>{"x", "y", "z"}, ",", 3);
    const double scales[3] = {scaleX, scaleY, scaleZ};
    AccelAxesMap out{};
    for (int i = 0; i < 3; ++i) {
        const std::string a = axes.value()[i];
        bool found = false;
        for (const auto& e : kMap) {
            if (a == e.key) {
                const bool neg = e.key[0] == '-';
                out[i].pos = e.pos;
                out[i].scale = scales[e.pos] * (neg ? -1. : 1.);
                found = true;
                break;
            }
        }
        if (!found)
            throw ConfigError("Invalid axes_map parameter");
    }
    return out;
}

// ---------------------------------------------------------------------------
// AccelQueryHelper (adxl345.AccelQueryHelper)
// ---------------------------------------------------------------------------

AccelQueryHelper::AccelQueryHelper(Printer& printer) : printer_(&printer)
{
    PrinterObject* th = printer.lookupObject("toolhead", nullptr).get();
    const double pt = th ? th->getLastMoveTime() : 0.;
    requestStartTime_ = requestEndTime_ = pt;
}

Task<void> AccelQueryHelper::finishMeasurements()
{
    PrinterObject* th = printer_->lookupObject("toolhead", nullptr).get();
    if (!th)
        throw CommandError("toolhead object not available");
    requestEndTime_ = th->getLastMoveTime();
    if (auto* toolhead = dynamic_cast<ToolHead*>(th))
        co_await toolhead->waitMovesTask();
    else
        th->waitMoves();
    isFinished_ = true;
}

bool AccelQueryHelper::handleBatch(const StatusMap& msg)
{
    if (isFinished_)
        return false;
    if (msgs_.size() >= 10000)
        return false;
    msgs_.push_back(cloneStatusMap(msg));
    return true;
}

bool AccelQueryHelper::hasValidSamples() const
{
    for (const auto& msg : msgs_) {
        auto it = msg.items.find("data");
        if (it == msg.items.end())
            continue;
        const StatusList* data = asList(it->second);
        if (!data || data->items.empty())
            continue;
        const StatusList* first = asList(data->items.front());
        const StatusList* last = asList(data->items.back());
        if (!first || !last || first->items.empty() ||
            last->items.empty())
            continue;
        const double firstTime = asDouble(first->items[0]);
        const double lastTime = asDouble(last->items[0]);
        if (firstTime > requestEndTime_ || lastTime < requestStartTime_)
            continue;
        return true;
    }
    return false;
}

const std::vector<AccelSample>& AccelQueryHelper::getSamples()
{
    if (msgs_.empty())
        return samples_;
    size_t total = 0;
    for (const auto& msg : msgs_) {
        auto it = msg.items.find("data");
        if (it == msg.items.end())
            continue;
        if (const StatusList* data = asList(it->second))
            total += data->items.size();
    }
    size_t count = 0;
    samples_.assign(total, AccelSample{});
    for (const auto& msg : msgs_) {
        auto it = msg.items.find("data");
        if (it == msg.items.end())
            continue;
        const StatusList* data = asList(it->second);
        if (!data)
            continue;
        for (const auto& rowV : data->items) {
            const StatusList* row = asList(rowV);
            if (!row || row->items.size() < 4)
                continue;
            const double t = asDouble(row->items[0]);
            if (t < requestStartTime_)
                continue;
            if (t > requestEndTime_)
                break; // upstream breaks out of the inner loop only
            AccelSample& s = samples_[count++];
            s.time = t;
            s.x = asDouble(row->items[1]);
            s.y = asDouble(row->items[2]);
            s.z = asDouble(row->items[3]);
        }
    }
    samples_.resize(count);
    return samples_;
}

void AccelQueryHelper::writeToFile(const std::string& filename) const
{
    const auto& samples =
        samples_.empty() ? const_cast<AccelQueryHelper*>(this)->getSamples()
                         : samples_;
    std::ofstream f(filename);
    if (!f)
        throw CommandError("Failed to open " + filename);
    f << "#time,accel_x,accel_y,accel_z\n";
    char buf[128];
    for (const auto& s : samples) {
        std::snprintf(buf, sizeof(buf), "%.6f,%.6f,%.6f,%.6f\n", s.time,
                      s.x, s.y, s.z);
        f << buf;
    }
}

// ---------------------------------------------------------------------------
// AccelCommandHelper (adxl345.AccelCommandHelper)
// ---------------------------------------------------------------------------

AccelCommandHelper::AccelCommandHelper(ConfigWrapper& config,
                                       IAccelChip& chip)
    : printer_(config.getPrinter()), chip_(&chip)
{
    const auto parts = splitName(config.getName());
    baseName_ = parts.empty() ? config.getName() : parts.front();
    name_ = parts.empty() ? config.getName() : parts.back();
    GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
    if (!gcode)
        throw ConfigError("gcode object not available");
    try {
        registerCommands(name_);
    } catch (const ConfigError&) {
        throw ConfigError("Accelerometer with name '" + name_ +
                          "' already defined");
    }
    if (parts.size() == 1) {
        try {
            registerCommands(std::nullopt);
        } catch (const ConfigError&) {
            throw ConfigError(
                "Default accelerometer already defined; section '" +
                baseName_ + "' must include an additional name, e.g. '" +
                baseName_ + " second_accelerometer'");
        }
    }
}

void AccelCommandHelper::registerCommands(
    const std::optional<std::string>& name)
{
    GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
    const std::optional<std::string> value = name;
    gcode->registerMuxCommand(
        "ACCELEROMETER_MEASURE", "CHIP", value,
        [this](GcodeCommand& g) { cmdMeasure(g); },
        "Start/stop accelerometer");
    gcode->registerMuxCommand(
        "ACCELEROMETER_QUERY", "CHIP", value,
        [this](GcodeCommand& g) { cmdQuery(g); },
        "Query accelerometer for the current values");
    gcode->registerMuxCommand(
        "ACCELEROMETER_DEBUG_READ", "CHIP", value,
        [this](GcodeCommand& g) { cmdDebugRead(g); },
        "Query register (for debugging)");
    gcode->registerMuxCommand(
        "ACCELEROMETER_DEBUG_WRITE", "CHIP", value,
        [this](GcodeCommand& g) { cmdDebugWrite(g); },
        "Set register (for debugging)");
}

void AccelCommandHelper::schedule(Task<void> task)
{
    pendingTasks_.push_back(std::move(task));
}

void AccelCommandHelper::cmdMeasure(GcodeCommand& gcmd)
{
    if (!bgClient_) {
        bgClient_ = chip_->startInternalClient();
        gcmd.responder()->respondInfo("accelerometer measurements started");
        return;
    }
    std::string name = gcmd.get("NAME", timestampName());
    std::string stripped;
    stripped.reserve(name.size());
    for (char c : name)
        if (c != '-' && c != '_')
            stripped += c;
    if (stripped.empty() ||
        !std::all_of(stripped.begin(), stripped.end(),
                     [](unsigned char c) { return std::isalnum(c); }))
        throw CommandError("Invalid NAME parameter");
    auto client = bgClient_;
    bgClient_.reset();
    std::string filename;
    if (baseName_ == name)
        filename = "/tmp/" + baseName_ + "-" + name + ".csv";
    else
        filename = "/tmp/" + baseName_ + "-" + name_ + "-" + name + ".csv";
    GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
    auto durable = durableGcmd(*gcode, gcmd);
    schedule(runGuardedAccel(
        cmdMeasureStop(client, name, filename, durable), *printer_,
        *gcode));
}

Task<void> AccelCommandHelper::cmdMeasureStop(
    std::shared_ptr<AccelQueryHelper> client, std::string /*name*/,
    std::string filename, std::shared_ptr<GcodeCommand> gcmd)
{
    co_await client->finishMeasurements();
    client->writeToFile(filename);
    gcmd->responder()->respondInfo(
        "Writing raw accelerometer data to " + filename + " file");
    co_return;
}

void AccelCommandHelper::cmdQuery(GcodeCommand& gcmd)
{
    auto client = chip_->startInternalClient();
    PrinterObject* th = printer_->lookupObject("toolhead", nullptr).get();
    if (th)
        th->dwell(1.);
    GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
    auto durable = durableGcmd(*gcode, gcmd);
    schedule(runGuardedAccel(cmdQueryRun(client, durable), *printer_,
                             *gcode));
}

Task<void> AccelCommandHelper::cmdQueryRun(
    std::shared_ptr<AccelQueryHelper> client,
    std::shared_ptr<GcodeCommand> gcmd)
{
    co_await client->finishMeasurements();
    const auto& values = client->getSamples();
    if (values.empty())
        throw CommandError("No accelerometer measurements found");
    const AccelSample& last = values.back();
    gcmd->responder()->respondInfo(std::format(
        "accelerometer values (x, y, z): {:.6f}, {:.6f}, {:.6f}", last.x,
        last.y, last.z));
    co_return;
}

void AccelCommandHelper::cmdDebugRead(GcodeCommand& gcmd)
{
    const int64_t reg = gcmdIntBase0(gcmd, "REG", 0, 127);
    GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
    auto durable = durableGcmd(*gcode, gcmd);
    schedule(runGuardedAccel(
        cmdDebugReadRun(static_cast<int>(reg), durable), *printer_,
        *gcode));
}

Task<void> AccelCommandHelper::cmdDebugReadRun(
    int reg, std::shared_ptr<GcodeCommand> gcmd)
{
    const int val = co_await chip_->readReg(reg);
    gcmd->responder()->respondInfo(
        std::format("Accelerometer REG[0x{:x}] = 0x{:x}", reg, val));
    co_return;
}

void AccelCommandHelper::cmdDebugWrite(GcodeCommand& gcmd)
{
    const int64_t reg = gcmdIntBase0(gcmd, "REG", 0, 127);
    const int64_t val = gcmdIntBase0(gcmd, "VAL", 0, 255);
    GcodeDispatch* gcode = lookupObj<GcodeDispatch>(*printer_, "gcode");
    auto durable = durableGcmd(*gcode, gcmd);
    schedule(runGuardedAccel(
        cmdDebugWriteRun(static_cast<int>(reg), static_cast<int>(val),
                         durable),
        *printer_, *gcode));
}

Task<void> AccelCommandHelper::cmdDebugWriteRun(
    int reg, int val, std::shared_ptr<GcodeCommand> gcmd)
{
    co_await chip_->setReg(reg, val);
    co_return;
}

// ---------------------------------------------------------------------------
// AccelChipBase helpers
// ---------------------------------------------------------------------------

StatusMap AccelChipBase::batchResult(const std::vector<AccelSample>& samples,
                                     int errors, int overflows)
{
    if (samples.empty())
        return {};
    return encodeBatchMsg(samples, errors, overflows);
}

std::array<double, 3> AccelChipBase::applyAxesMap(int64_t rx, int64_t ry,
                                                  int64_t rz) const
{
    const int64_t raw[3] = {rx, ry, rz};
    std::array<double, 3> out{};
    out[0] = pyRound(raw[axesMap[0].pos] * axesMap[0].scale, 6);
    out[1] = pyRound(raw[axesMap[1].pos] * axesMap[1].scale, 6);
    out[2] = pyRound(raw[axesMap[2].pos] * axesMap[2].scale, 6);
    return out;
}

/// Build the standard bulk-reader tail shared by all chips:
/// lookup "query_<chip> oid=%c rest_ticks=%u" and set up the
/// FixedFreqReader status query.
void setupBulkQuery(Mcu& mcu, AccelChipBase& base,
                    const std::string& chipName)
{
    base.queryCmd = mcu.lookupCommand(
        "query_" + chipName + " oid=%c rest_ticks=%u", base.cmdQueue);
    base.ffreader->setupQueryCommand("query_" + chipName +
                                         "_status oid=%c",
                                     base.oid, base.cmdQueue);
}

// ---------------------------------------------------------------------------
// ADXL345 (adxl345.py)
// ---------------------------------------------------------------------------

namespace {

// adxl345.QUERY_RATES
const std::map<int, int>& adxlQueryRates()
{
    static const std::map<int, int> rates = {
        {25, 0x8}, {50, 0x9}, {100, 0xa}, {200, 0xb}, {400, 0xc},
        {800, 0xd}, {1600, 0xe}, {3200, 0xf},
    };
    return rates;
}

constexpr int kAdxlRegDEVID = 0x00;
constexpr int kAdxlRegBWRate = 0x2C;
constexpr int kAdxlRegPowerCtl = 0x2D;
constexpr int kAdxlRegDataFormat = 0x31;
constexpr int kAdxlRegFifoCtl = 0x38;
constexpr int kAdxlRegModRead = 0x80;
constexpr int kAdxlDevId = 0xE5;
constexpr int kAdxlSetFifoCtl = 0x90;

} // namespace

Adxl345::Adxl345(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), cmdHelper_(config, *this)
{
    Printer* printer = config.getPrinter();
    base_.printer = printer;
    base_.name = lastNameToken(config.getName());
    base_.axesMap = readAccelAxesMap(config, kAdxl345ScaleXy,
                                     kAdxl345ScaleXy, kAdxl345ScaleZ);
    base_.dataRate = static_cast<int>(
        config.getIntOr("rate", 3200).value_or(3200));
    if (!adxlQueryRates().count(base_.dataRate))
        throw ConfigError("Invalid rate parameter: " +
                          std::to_string(base_.dataRate));
    base_.spi = mcuSpiFromConfig(config, 3, "cs_pin", 5000000);
    base_.mcu = &base_.spi->getMcu();
    base_.oid = base_.mcu->createOid();
    base_.busType = "spi";
    base_.busOid = base_.spi->getOid();
    base_.busOidType = "spi";
    base_.mcu->addConfigCmd(std::format(
        "config_adxl345 oid={} spi_oid={}", base_.oid, base_.busOid));
    base_.mcu->addConfigCmd(
        std::format("query_adxl345 oid={} rest_ticks=0", base_.oid),
        false, true);
    base_.mcu->registerConfigCallback([this] {
        base_.cmdQueue = base_.spi->getCommandQueue();
        setupBulkQuery(*base_.mcu, base_, "adxl345");
    });
    const double chipSmooth = base_.dataRate * kAccelBatchUpdates * 2.;
    base_.ffreader = std::make_unique<FixedFreqReader>(
        *base_.mcu, chipSmooth, 5, unpackAdxl345);
    base_.batchBulk = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double t) { return processBatch(t); },
        [this] { return startMeasurements(); },
        [this] { return finishMeasurements(); }, kAccelBatchUpdates);
    base_.chipLabel = "ADXL345";
    addAccelDumpEndpoint(base_, "adxl345/dump_adxl345");
}

std::shared_ptr<AccelQueryHelper> Adxl345::startInternalClient()
{
    auto aqh = std::make_shared<AccelQueryHelper>(*base_.printer);
    base_.batchBulk->addClient(
        [aqh](const StatusMap& msg) { return aqh->handleBatch(msg); });
    return aqh;
}

Task<int> Adxl345::readReg(int reg)
{
    const ResponseParams params = co_await base_.spi->spiTransfer(
        {static_cast<uint8_t>(reg | kAdxlRegModRead), 0x00});
    co_return respByte(params, 1);
}

Task<void> Adxl345::setReg(int reg, int val, int64_t minClock)
{
    base_.spi->spiSend({static_cast<uint8_t>(reg),
                        static_cast<uint8_t>(val & 0xFF)}, minClock);
    const int stored = co_await readReg(reg);
    if (stored != (val & 0xFF))
        throw CommandError(std::format(
            "Failed to set ADXL345 register [0x{:x}] to 0x{:x}: got 0x{:x}. "
            "This is generally indicative of connection problems "
            "(e.g. faulty wiring) or a faulty adxl345 chip.",
            reg, val, stored));
    co_return;
}

void Adxl345::convertSamples(std::vector<BulkSample>& samples,
                             std::vector<AccelSample>& out)
{
    out.clear();
    out.reserve(samples.size());
    for (auto& s : samples) {
        // values: xlow, ylow, zlow, xzhigh, yzhigh
        const int64_t xlow = s.values[0], ylow = s.values[1];
        const int64_t zlow = s.values[2], xzh = s.values[3];
        const int64_t yzh = s.values[4];
        if (yzh & 0x80) {
            base_.lastErrorCount++;
            continue;
        }
        const int64_t rx = (xlow | ((xzh & 0x1f) << 8)) -
                           ((xzh & 0x10) << 9);
        const int64_t ry = (ylow | ((yzh & 0x1f) << 8)) -
                           ((yzh & 0x10) << 9);
        const int64_t rz = ((zlow | ((xzh & 0xe0) << 3) |
                            ((yzh & 0xe0) << 6)) -
                           ((yzh & 0x40) << 7));
        const auto xyz = base_.applyAxesMap(rx, ry, rz);
        out.push_back(AccelSample{pyRound(s.time, 6), xyz[0], xyz[1],
                                  xyz[2]});
    }
}

Task<void> Adxl345::startMeasurements()
{
    const int devId = co_await readReg(kAdxlRegDEVID);
    if (devId != kAdxlDevId)
        throw CommandError(std::format(
            "Invalid adxl345 id (got {:x} vs {:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty adxl345 chip.",
            devId, kAdxlDevId));
    co_await setReg(kAdxlRegPowerCtl, 0x00);
    co_await setReg(kAdxlRegDataFormat, 0x0B);
    co_await setReg(kAdxlRegFifoCtl, 0x00);
    co_await setReg(kAdxlRegBWRate,
                    adxlQueryRates().at(base_.dataRate));
    co_await setReg(kAdxlRegFifoCtl, kAdxlSetFifoCtl);
    const int64_t restTicks =
        base_.mcu->secondsToClock(4. / base_.dataRate);
    base_.queryCmd->send({pi(base_.oid), pi(restTicks)});
    co_await setReg(kAdxlRegPowerCtl, 0x08);
    base_.printer->log(std::format("ADXL345 starting '{}' measurements",
                                   base_.name));
    co_await base_.ffreader->noteStart();
    base_.lastErrorCount = 0;
    co_return;
}

Task<void> Adxl345::finishMeasurements()
{
    co_await setReg(kAdxlRegPowerCtl, 0x00);
    base_.queryCmd->send({pi(base_.oid), pi(0)});
    base_.ffreader->noteEnd();
    base_.printer->log(std::format("ADXL345 finished '{}' measurements",
                                   base_.name));
    co_return;
}

Task<StatusMap> Adxl345::processBatch(double /*eventtime*/)
{
    auto samples = co_await base_.ffreader->pullSamples();
    std::vector<AccelSample> out;
    convertSamples(samples, out);
    co_return AccelChipBase::batchResult(
        out, base_.lastErrorCount, base_.ffreader->getLastOverflows());
}

// ---------------------------------------------------------------------------
// BMI160 (bmi160.py)
// ---------------------------------------------------------------------------

namespace {

constexpr int kBmiRegChipId = 0x00;
constexpr int kBmiRegAccDataStart = 0x12;
constexpr int kBmiRegAccConf = 0x40;
constexpr int kBmiRegAccRange = 0x41;
constexpr int kBmiRegFifoDowns = 0x45;
constexpr int kBmiRegFifoConfig0 = 0x46;
constexpr int kBmiRegFifoConfig1 = 0x47;
constexpr int kBmiRegCmd = 0x7E;
constexpr int kBmiRegModRead = 0x80;
constexpr int kBmiI2cAddr = 0x69;
constexpr int kBmiDevId = 0xD1;
constexpr int kBmiCmdAccPmSuspend = 0x10;
constexpr int kBmiCmdAccPmNormal = 0x11;
constexpr int kBmiCmdFifoFlush = 0xB0;
constexpr int kBmiSetAccConf1600Hz = 0x2C;
constexpr int kBmiSetAccRange16g = 0x0C;
constexpr int kBmiSetFifoConfig1 = 0x40;
constexpr int kBmiSetFifoDowns = 0x00;

} // namespace

Bmi160::Bmi160(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), cmdHelper_(config, *this)
{
    Printer* printer = config.getPrinter();
    base_.printer = printer;
    base_.name = lastNameToken(config.getName());
    base_.axesMap = readAccelAxesMap(config, kBmi160Scale, kBmi160Scale,
                                     kBmi160Scale);
    base_.dataRate = 1600;
    if (config.getOr("cs_pin", std::nullopt).has_value()) {
        base_.spi = mcuSpiFromConfig(config, 0, "cs_pin", 1000000);
        base_.busType = "spi";
    } else {
        base_.i2c = mcuI2cFromConfig(config, kBmiI2cAddr, 400000);
        base_.busType = "i2c";
    }
    base_.mcu = base_.spi ? &base_.spi->getMcu()
                                  : &base_.i2c->getMcu();
    base_.oid = base_.mcu->createOid();
    base_.busOid = base_.spi ? base_.spi->getOid() : base_.i2c->getOid();
    base_.busOidType = base_.busType;
    base_.mcu->addConfigCmd(std::format(
        "config_bmi160 oid={} bus_oid={} bus_oid_type={}", base_.oid,
        base_.busOid, base_.busType));
    base_.mcu->addConfigCmd(
        std::format("query_bmi160 oid={} rest_ticks=0", base_.oid),
        false, true);
    base_.mcu->registerConfigCallback([this] {
        base_.cmdQueue = base_.spi ? base_.spi->getCommandQueue()
                                   : base_.i2c->getCommandQueue();
        setupBulkQuery(*base_.mcu, base_, "bmi160");
    });
    const double chipSmooth = base_.dataRate * kAccelBatchUpdates * 2.;
    base_.ffreader = std::make_unique<FixedFreqReader>(
        *base_.mcu, chipSmooth, 6, unpackLe3);
    base_.batchBulk = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double t) { return processBatch(t); },
        [this] { return startMeasurements(); },
        [this] { return finishMeasurements(); }, kAccelBatchUpdates);
    base_.chipLabel = "BMI160";
    addAccelDumpEndpoint(base_, "bmi160/dump_bmi160");
}

std::shared_ptr<AccelQueryHelper> Bmi160::startInternalClient()
{
    auto aqh = std::make_shared<AccelQueryHelper>(*base_.printer);
    base_.batchBulk->addClient(
        [aqh](const StatusMap& msg) { return aqh->handleBatch(msg); });
    return aqh;
}

Task<int> Bmi160::readReg(int reg)
{
    if (base_.spi) {
        const ResponseParams params = co_await base_.spi->spiTransfer(
            {static_cast<uint8_t>(reg | kBmiRegModRead), 0x00});
        co_return respByte(params, 1);
    }
    const ResponseParams params =
        co_await base_.i2c->i2cRead({static_cast<uint8_t>(reg)}, 1);
    co_return respByte(params, 0);
}

Task<void> Bmi160::setReg(int reg, int val, int64_t minClock)
{
    if (base_.spi) {
        co_await base_.spi->spiTransfer(
            {static_cast<uint8_t>(reg), static_cast<uint8_t>(val & 0xFF)},
            minClock);
    } else {
        co_await base_.i2c->i2cWriteAsync(
            {static_cast<uint8_t>(reg), static_cast<uint8_t>(val & 0xFF)},
            minClock);
    }
    co_await reactorSleep(base_.printer->reactor(), 0.002);
    // Don't verify CMD register (0x7E) or registers below 0x40
    if (reg >= 0x40 && reg != kBmiRegCmd) {
        const int stored = co_await readReg(reg);
        if (stored != (val & 0xFF))
            throw CommandError(std::format(
                "Failed to set BMI160 register [0x{:x}] to 0x{:x}: "
                "got 0x{:x}. This is generally indicative of connection "
                "problems (e.g. faulty wiring) or a faulty bmi160 chip.",
                reg, val, stored));
    }
    co_return;
}

void Bmi160::convertSamples(std::vector<BulkSample>& samples,
                            std::vector<AccelSample>& out)
{
    out.clear();
    out.reserve(samples.size());
    for (auto& s : samples) {
        const auto xyz = base_.applyAxesMap(s.values[0], s.values[1],
                                            s.values[2]);
        out.push_back(AccelSample{pyRound(s.time, 6), xyz[0], xyz[1],
                                  xyz[2]});
    }
}

Task<void> Bmi160::startMeasurements()
{
    if (base_.spi) {
        co_await readReg(0x7F); // dummy read: force SPI mode
        co_await reactorSleep(base_.printer->reactor(), 0.010);
    }
    const int devId = co_await readReg(kBmiRegChipId);
    if (devId != kBmiDevId)
        throw CommandError(std::format(
            "Invalid bmi160 id (got {:x} vs {:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty bmi160 chip.",
            devId, kBmiDevId));
    co_await setReg(kBmiRegCmd, kBmiCmdAccPmNormal);
    co_await reactorSleep(base_.printer->reactor(), 0.050);
    co_await setReg(kBmiRegAccConf, kBmiSetAccConf1600Hz);
    co_await setReg(kBmiRegAccRange, kBmiSetAccRange16g);
    co_await setReg(kBmiRegFifoDowns, kBmiSetFifoDowns);
    co_await setReg(kBmiRegFifoConfig1, kBmiSetFifoConfig1);
    co_await setReg(kBmiRegCmd, kBmiCmdFifoFlush);
    co_await reactorSleep(base_.printer->reactor(), 0.010);
    const int64_t restTicks =
        base_.mcu->secondsToClock(4. / base_.dataRate);
    base_.queryCmd->send({pi(base_.oid), pi(restTicks)});
    base_.printer->log(std::format("BMI160 starting '{}' measurements",
                                   base_.name));
    co_await base_.ffreader->noteStart();
    base_.lastErrorCount = 0;
    co_return;
}

Task<void> Bmi160::finishMeasurements()
{
    co_await setReg(kBmiRegCmd, kBmiCmdAccPmSuspend);
    base_.queryCmd->send({pi(base_.oid), pi(0)});
    base_.ffreader->noteEnd();
    base_.printer->log(std::format("BMI160 finished '{}' measurements",
                                   base_.name));
    co_return;
}

Task<StatusMap> Bmi160::processBatch(double /*eventtime*/)
{
    auto samples = co_await base_.ffreader->pullSamples();
    std::vector<AccelSample> out;
    convertSamples(samples, out);
    co_return AccelChipBase::batchResult(
        out, base_.lastErrorCount, base_.ffreader->getLastOverflows());
}

// ---------------------------------------------------------------------------
// ICM20948 (icm20948.py) — I2C only
// ---------------------------------------------------------------------------

namespace {

constexpr int kIcmAddr = 0x68;
constexpr int kIcmRegDevId = 0x00;
constexpr int kIcmRegFifoEn = 0x67;
constexpr int kIcmRegAccelSmplrtDiv1 = 0x10;
constexpr int kIcmRegAccelSmplrtDiv2 = 0x11;
constexpr int kIcmRegAccelConfig = 0x14;
constexpr int kIcmRegUserCtrl = 0x03;
constexpr int kIcmRegPwrMgmt1 = 0x06;
constexpr int kIcmRegPwrMgmt2 = 0x07;
constexpr int kIcmRegIntStatus = 0x19;
constexpr int kIcmRegBankSel = 0x7F;
constexpr int kIcmSetBank0 = 0x00;
constexpr int kIcmSetBank1 = 0x10;
constexpr int kIcmSetBank2 = 0x20;
constexpr int kIcmSetBank3 = 0x30;
constexpr int kIcmSetAccelConfig = 0x06;
constexpr int kIcmSetPwrMgmt1Wake = 0x01;
constexpr int kIcmSetPwrMgmt1Sleep = 0x41;
constexpr int kIcmSetPwrMgmt2AccelOn = 0x07;
constexpr int kIcmSetPwrMgmt2Off = 0x3F;
constexpr int kIcmSetUserFifoReset = 0x0E;
constexpr int kIcmSetUserFifoEn = 0x40;
constexpr int kIcmSetEnableFifo = 0x10;
constexpr int kIcmSetDisableFifo = 0x00;

} // namespace

Icm20948::Icm20948(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), cmdHelper_(config, *this)
{
    Printer* printer = config.getPrinter();
    base_.printer = printer;
    base_.name = lastNameToken(config.getName());
    base_.axesMap = readAccelAxesMap(config, kIcm20948Scale,
                                     kIcm20948Scale, kIcm20948Scale);
    base_.dataRate = static_cast<int>(
        config.getIntOr("rate", 4500).value_or(4500));
    if (base_.dataRate != 4500)
        throw ConfigError("Invalid rate parameter: " +
                          std::to_string(base_.dataRate));
    base_.i2c = mcuI2cFromConfig(config, kIcmAddr, 400000);
    base_.mcu = &base_.i2c->getMcu();
    base_.oid = base_.mcu->createOid();
    base_.busType = "i2c";
    base_.busOid = base_.i2c->getOid();
    base_.busOidType = "i2c";
    base_.mcu->registerConfigCallback([this] {
        base_.mcu->addConfigCmd(std::format(
            "config_icm20948 oid={} i2c_oid={}", base_.oid,
            base_.busOid));
        base_.mcu->addConfigCmd(
            std::format("query_icm20948 oid={} rest_ticks=0",
                        base_.oid),
            false, true);
        base_.cmdQueue = base_.i2c->getCommandQueue();
        setupBulkQuery(*base_.mcu, base_, "icm20948");
    });
    const double chipSmooth = base_.dataRate * kAccelBatchUpdates * 2.;
    base_.ffreader = std::make_unique<FixedFreqReader>(
        *base_.mcu, chipSmooth, 6, unpackBe3);
    base_.batchBulk = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double t) { return processBatch(t); },
        [this] { return startMeasurements(); },
        [this] { return finishMeasurements(); }, kAccelBatchUpdates);
    base_.chipLabel = "ICM20948";
    addAccelDumpEndpoint(base_, "icm20948/dump_icm20948");
}

std::shared_ptr<AccelQueryHelper> Icm20948::startInternalClient()
{
    auto aqh = std::make_shared<AccelQueryHelper>(*base_.printer);
    base_.batchBulk->addClient(
        [aqh](const StatusMap& msg) { return aqh->handleBatch(msg); });
    return aqh;
}

Task<int> Icm20948::readReg(int reg)
{
    const ResponseParams params =
        co_await base_.i2c->i2cRead({static_cast<uint8_t>(reg)}, 1);
    co_return respByte(params, 0);
}

Task<void> Icm20948::setReg(int reg, int val, int64_t minClock)
{
    co_await base_.i2c->i2cWriteAsync(
        {static_cast<uint8_t>(reg), static_cast<uint8_t>(val & 0xFF)},
        minClock);
    co_return;
}

void Icm20948::convertSamples(std::vector<BulkSample>& samples,
                              std::vector<AccelSample>& out)
{
    out.clear();
    out.reserve(samples.size());
    for (auto& s : samples) {
        const auto xyz = base_.applyAxesMap(s.values[0], s.values[1],
                                            s.values[2]);
        out.push_back(AccelSample{pyRound(s.time, 6), xyz[0], xyz[1],
                                  xyz[2]});
    }
}

Task<void> Icm20948::startMeasurements()
{
    const int devId = co_await readReg(kIcmRegDevId);
    static const std::map<int, std::string> kDevIds = {{0xEA, "icm-20948"}};
    auto it = kDevIds.find(devId);
    if (it == kDevIds.end())
        throw CommandError(std::format(
            "Invalid icm20948 id (got {:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty chip.",
            devId));
    base_.printer->log(std::format("Found {} with id {:x}", it->second,
                                   devId));
    co_await setReg(kIcmRegPwrMgmt1, kIcmSetPwrMgmt1Wake);
    co_await setReg(kIcmRegPwrMgmt2, kIcmSetPwrMgmt2AccelOn);
    co_await readReg(kIcmRegDevId); // dummy read: flush queues
    co_await setReg(kIcmRegAccelSmplrtDiv1, 0x00);
    co_await setReg(kIcmRegAccelSmplrtDiv2, 0x00);
    co_await setReg(kIcmRegBankSel, kIcmSetBank2);
    co_await setReg(kIcmRegAccelConfig, kIcmSetAccelConfig);
    co_await setReg(kIcmRegBankSel, kIcmSetBank0);
    co_await setReg(kIcmRegFifoEn, kIcmSetDisableFifo);
    co_await setReg(kIcmRegUserCtrl, kIcmSetUserFifoReset);
    co_await setReg(kIcmRegUserCtrl, kIcmSetUserFifoEn);
    co_await readReg(kIcmRegIntStatus); // clear FIFO overflow flag
    const int64_t restTicks =
        base_.mcu->secondsToClock(4. / base_.dataRate);
    base_.queryCmd->send({pi(base_.oid), pi(restTicks)});
    co_await setReg(kIcmRegFifoEn, kIcmSetEnableFifo);
    base_.printer->log(std::format("ICM20948 starting '{}' measurements",
                                   base_.name));
    co_await base_.ffreader->noteStart();
    base_.lastErrorCount = 0;
    co_return;
}

Task<void> Icm20948::finishMeasurements()
{
    co_await setReg(kIcmRegFifoEn, kIcmSetDisableFifo);
    base_.queryCmd->send({pi(base_.oid), pi(0)});
    base_.ffreader->noteEnd();
    base_.printer->log(std::format("ICM20948 finished '{}' measurements",
                                   base_.name));
    co_await setReg(kIcmRegPwrMgmt1, kIcmSetPwrMgmt1Sleep);
    co_await setReg(kIcmRegPwrMgmt2, kIcmSetPwrMgmt2Off);
    co_return;
}

Task<StatusMap> Icm20948::processBatch(double /*eventtime*/)
{
    auto samples = co_await base_.ffreader->pullSamples();
    std::vector<AccelSample> out;
    convertSamples(samples, out);
    co_return AccelChipBase::batchResult(
        out, base_.lastErrorCount, base_.ffreader->getLastOverflows());
}

// ---------------------------------------------------------------------------
// LIS2DW / LIS3DH (lis2dw.py + lis3dh.py)
// ---------------------------------------------------------------------------

namespace {

constexpr int kLisRegWhoAmI = 0x0F;
constexpr int kLisRegCtrl1 = 0x20;
constexpr int kLisRegCtrl2 = 0x21;
constexpr int kLisRegCtrl3 = 0x22;
constexpr int kLisRegCtrl4 = 0x23;
constexpr int kLisRegCtrl5 = 0x24;
constexpr int kLisRegCtrl6 = 0x25;
constexpr int kLisRegStatus = 0x27;
constexpr int kLisRegFifoCtrl = 0x2E;
constexpr int kLisRegModRead = 0x80;
constexpr int kLisI2cAddr = 0x19;
constexpr int kLis2dwDevId = 0x44;
constexpr int kLis3dhDevId = 0x33;

} // namespace

Lis2dw::Lis2dw(ConfigWrapper& config, const std::string& lisType)
    : PrinterObject(config.getPrinter()),
      lisType_(lisType),
      cmdHelper_(config, *this)
{
    Printer* printer = config.getPrinter();
    base_.printer = printer;
    base_.name = lastNameToken(config.getName());
    const bool isLis2dw = lisType_ == kLis2dwType;
    base_.axesMap =
        readAccelAxesMap(config, isLis2dw ? kLis2dwScale : kLis3dhScale,
                         isLis2dw ? kLis2dwScale : kLis3dhScale,
                         isLis2dw ? kLis2dwScale : kLis3dhScale);
    base_.dataRate = isLis2dw ? 1600 : 1344;
    if (config.getOr("cs_pin", std::nullopt).has_value()) {
        base_.spi = mcuSpiFromConfig(config, 3, "cs_pin", 5000000);
        base_.busType = "spi";
    } else {
        base_.i2c = mcuI2cFromConfig(config, kLisI2cAddr, 400000);
        base_.busType = "i2c";
    }
    base_.mcu = base_.spi ? &base_.spi->getMcu()
                                  : &base_.i2c->getMcu();
    base_.oid = base_.mcu->createOid();
    base_.busOid = base_.spi ? base_.spi->getOid() : base_.i2c->getOid();
    base_.busOidType = base_.busType;
    base_.mcu->addConfigCmd(std::format(
        "config_lis2dw oid={} bus_oid={} bus_oid_type={} lis_chip_type={}",
        base_.oid, base_.busOid, base_.busType, lisType_));
    base_.mcu->addConfigCmd(
        std::format("query_lis2dw oid={} rest_ticks=0", base_.oid),
        false, true);
    base_.mcu->registerConfigCallback([this] {
        base_.cmdQueue = base_.spi ? base_.spi->getCommandQueue()
                                   : base_.i2c->getCommandQueue();
        setupBulkQuery(*base_.mcu, base_, "lis2dw");
    });
    const double chipSmooth = base_.dataRate * kAccelBatchUpdates * 2.;
    base_.ffreader = std::make_unique<FixedFreqReader>(
        *base_.mcu, chipSmooth, 6, unpackLe3);
    base_.batchBulk = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double t) { return processBatch(t); },
        [this] { return startMeasurements(); },
        [this] { return finishMeasurements(); }, kAccelBatchUpdates);
    base_.chipLabel = lisType_;
    addAccelDumpEndpoint(base_, "lis2dw/dump_lis2dw");
}

std::shared_ptr<AccelQueryHelper> Lis2dw::startInternalClient()
{
    auto aqh = std::make_shared<AccelQueryHelper>(*base_.printer);
    base_.batchBulk->addClient(
        [aqh](const StatusMap& msg) { return aqh->handleBatch(msg); });
    return aqh;
}

Task<int> Lis2dw::readReg(int reg)
{
    if (base_.spi) {
        const ResponseParams params = co_await base_.spi->spiTransfer(
            {static_cast<uint8_t>(reg | kLisRegModRead), 0x00});
        co_return respByte(params, 1);
    }
    const ResponseParams params =
        co_await base_.i2c->i2cRead({static_cast<uint8_t>(reg)}, 1);
    co_return respByte(params, 0);
}

Task<void> Lis2dw::setReg(int reg, int val, int64_t minClock)
{
    if (base_.spi) {
        base_.spi->spiSend({static_cast<uint8_t>(reg),
                            static_cast<uint8_t>(val & 0xFF)}, minClock);
    } else {
        co_await base_.i2c->i2cWriteAsync(
            {static_cast<uint8_t>(reg), static_cast<uint8_t>(val & 0xFF)},
            minClock);
    }
    const int stored = co_await readReg(reg);
    if (stored != (val & 0xFF))
        throw CommandError(std::format(
            "Failed to set {} register [0x{:x}] to 0x{:x}: got 0x{:x}. "
            "This is generally indicative of connection problems "
            "(e.g. faulty wiring) or a faulty {} chip.",
            lisType_, reg, val, stored, lisType_ == kLis2dwType
                                               ? "lis2dw"
                                               : "lis3dh"));
    co_return;
}

void Lis2dw::convertSamples(std::vector<BulkSample>& samples,
                            std::vector<AccelSample>& out)
{
    out.clear();
    out.reserve(samples.size());
    for (auto& s : samples) {
        const auto xyz = base_.applyAxesMap(s.values[0], s.values[1],
                                            s.values[2]);
        out.push_back(AccelSample{pyRound(s.time, 6), xyz[0], xyz[1],
                                  xyz[2]});
    }
}

Task<void> Lis2dw::startMeasurements()
{
    const int devId = co_await readReg(kLisRegWhoAmI);
    base_.printer->log(std::format("{}_dev_id: {:x}", lisType_, devId));
    if (lisType_ == kLis2dwType) {
        if (devId != kLis2dwDevId)
            throw CommandError(std::format(
                "Invalid lis2dw id (got {:x} vs {:x}).\n"
                "This is generally indicative of connection problems\n"
                "(e.g. faulty wiring) or a faulty lis2dw chip.",
                devId, kLis2dwDevId));
        if (base_.spi)
            co_await setReg(kLisRegCtrl2, 0x06); // Disable I2C
        co_await setReg(kLisRegCtrl6, 0x34);   // ODR/2, +-16g, LPF
        co_await setReg(kLisRegFifoCtrl, 0xC0); // Continuous overwrite
        co_await setReg(kLisRegCtrl1, 0x94);   // High-Performance 1600Hz
    } else {
        if (devId != kLis3dhDevId)
            throw CommandError(std::format(
                "Invalid lis3dh id (got {:x} vs {:x}).\n"
                "This is generally indicative of connection problems\n"
                "(e.g. faulty wiring) or a faulty lis3dh chip.",
                devId, kLis3dhDevId));
        co_await setReg(kLisRegCtrl1, 0x97); // HR mode 1344Hz, XYZ on
        co_await setReg(kLisRegCtrl2, 0);    // No filtering
        co_await setReg(kLisRegCtrl4, 0x38); // +-16g, High Resolution
        co_await setReg(kLisRegCtrl5, 0x40); // Enable FIFO
        co_await setReg(kLisRegFifoCtrl, 0x80); // Stream mode
    }
    const int64_t restTicks =
        base_.mcu->secondsToClock(4. / base_.dataRate);
    base_.queryCmd->send({pi(base_.oid), pi(restTicks)});
    co_await setReg(kLisRegFifoCtrl,
                    lisType_ == kLis2dwType ? 0xC0 : 0x80);
    base_.printer->log(std::format("{} starting '{}' measurements",
                                   lisType_, base_.name));
    co_await base_.ffreader->noteStart();
    base_.lastErrorCount = 0;
    co_return;
}

Task<void> Lis2dw::finishMeasurements()
{
    co_await setReg(kLisRegFifoCtrl, 0x00);
    base_.queryCmd->send({pi(base_.oid), pi(0)});
    base_.ffreader->noteEnd();
    base_.printer->log(std::format("{} finished '{}' measurements",
                                   lisType_, base_.name));
    co_await setReg(kLisRegFifoCtrl, 0x00);
    co_return;
}

Task<StatusMap> Lis2dw::processBatch(double /*eventtime*/)
{
    auto samples = co_await base_.ffreader->pullSamples();
    std::vector<AccelSample> out;
    convertSamples(samples, out);
    co_return AccelChipBase::batchResult(
        out, base_.lastErrorCount, base_.ffreader->getLastOverflows());
}

// ---------------------------------------------------------------------------
// MPU9250 (mpu9250.py) — I2C only
// ---------------------------------------------------------------------------

namespace {

constexpr int kMpuAddr = 0x68;
constexpr int kMpuRegDevId = 0x75;
constexpr int kMpuRegFifoEn = 0x23;
constexpr int kMpuRegSmplrtDiv = 0x19;
constexpr int kMpuRegConfig = 0x1A;
constexpr int kMpuRegAccelConfig = 0x1C;
constexpr int kMpuRegAccelConfig2 = 0x1D;
constexpr int kMpuRegUserCtrl = 0x6A;
constexpr int kMpuRegPwrMgmt1 = 0x6B;
constexpr int kMpuRegPwrMgmt2 = 0x6C;
constexpr int kMpuRegIntStatus = 0x3A;
constexpr int kMpuSetConfig = 0x01;
constexpr int kMpuSetAccelConfig = 0x10;
constexpr int kMpuSetAccelConfig2 = 0x08;
constexpr int kMpuSetPwrMgmt1Wake = 0x00;
constexpr int kMpuSetPwrMgmt1Sleep = 0x40;
constexpr int kMpuSetPwrMgmt2AccelOn = 0x07;
constexpr int kMpuSetPwrMgmt2Off = 0x3F;
constexpr int kMpuSetUserFifoReset = 0x04;
constexpr int kMpuSetUserFifoEn = 0x40;
constexpr int kMpuSetEnableFifo = 0x08;
constexpr int kMpuSetDisableFifo = 0x00;

const std::map<int, std::string>& mpuDevIds()
{
    static const std::map<int, std::string> ids = {
        {0x74, "mpu-9515"}, {0x73, "mpu-9255"}, {0x71, "mpu-9250"},
        {0x70, "mpu-6500"}, {0x68, "mpu-6050"},
        {0x75, "mpu-unknown (DEFECTIVE! USE WITH CAUTION!)"},
        {0x69, "mpu-unknown (DEFECTIVE! USE WITH CAUTION!)"},
    };
    return ids;
}

} // namespace

Mpu9250::Mpu9250(ConfigWrapper& config)
    : PrinterObject(config.getPrinter()), cmdHelper_(config, *this)
{
    Printer* printer = config.getPrinter();
    base_.printer = printer;
    base_.name = lastNameToken(config.getName());
    base_.axesMap = readAccelAxesMap(config, kMpu9250Scale,
                                     kMpu9250Scale, kMpu9250Scale);
    base_.dataRate = static_cast<int>(
        config.getIntOr("rate", 4000).value_or(4000));
    if (base_.dataRate != 4000)
        throw ConfigError("Invalid rate parameter: " +
                          std::to_string(base_.dataRate));
    base_.i2c = mcuI2cFromConfig(config, kMpuAddr, 400000);
    base_.mcu = &base_.i2c->getMcu();
    base_.oid = base_.mcu->createOid();
    base_.busType = "i2c";
    base_.busOid = base_.i2c->getOid();
    base_.busOidType = "i2c";
    base_.mcu->registerConfigCallback([this] {
        base_.mcu->addConfigCmd(std::format(
            "config_mpu9250 oid={} i2c_oid={}", base_.oid,
            base_.busOid));
        base_.mcu->addConfigCmd(
            std::format("query_mpu9250 oid={} rest_ticks=0",
                        base_.oid),
            false, true);
        base_.cmdQueue = base_.i2c->getCommandQueue();
        setupBulkQuery(*base_.mcu, base_, "mpu9250");
    });
    const double chipSmooth = base_.dataRate * kAccelBatchUpdates * 2.;
    base_.ffreader = std::make_unique<FixedFreqReader>(
        *base_.mcu, chipSmooth, 6, unpackBe3);
    base_.batchBulk = std::make_unique<BatchBulkHelper>(
        *printer,
        [this](double t) { return processBatch(t); },
        [this] { return startMeasurements(); },
        [this] { return finishMeasurements(); }, kAccelBatchUpdates);
    base_.chipLabel = "MPU9250";
    addAccelDumpEndpoint(base_, "mpu9250/dump_mpu9250");
}

std::shared_ptr<AccelQueryHelper> Mpu9250::startInternalClient()
{
    auto aqh = std::make_shared<AccelQueryHelper>(*base_.printer);
    base_.batchBulk->addClient(
        [aqh](const StatusMap& msg) { return aqh->handleBatch(msg); });
    return aqh;
}

Task<int> Mpu9250::readReg(int reg)
{
    const ResponseParams params =
        co_await base_.i2c->i2cRead({static_cast<uint8_t>(reg)}, 1);
    co_return respByte(params, 0);
}

Task<void> Mpu9250::setReg(int reg, int val, int64_t minClock)
{
    co_await base_.i2c->i2cWriteAsync(
        {static_cast<uint8_t>(reg), static_cast<uint8_t>(val & 0xFF)},
        minClock);
    co_return;
}

void Mpu9250::convertSamples(std::vector<BulkSample>& samples,
                             std::vector<AccelSample>& out)
{
    out.clear();
    out.reserve(samples.size());
    for (auto& s : samples) {
        const auto xyz = base_.applyAxesMap(s.values[0], s.values[1],
                                            s.values[2]);
        out.push_back(AccelSample{pyRound(s.time, 6), xyz[0], xyz[1],
                                  xyz[2]});
    }
}

Task<void> Mpu9250::startMeasurements()
{
    const int devId = co_await readReg(kMpuRegDevId);
    auto it = mpuDevIds().find(devId);
    if (it == mpuDevIds().end())
        throw CommandError(std::format(
            "Invalid mpu id (got {:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty chip.",
            devId));
    base_.printer->log(std::format("Found {} with id {:x}", it->second,
                                   devId));
    co_await setReg(kMpuRegPwrMgmt1, kMpuSetPwrMgmt1Wake);
    co_await setReg(kMpuRegPwrMgmt2, kMpuSetPwrMgmt2AccelOn);
    co_await readReg(kMpuRegDevId); // dummy read: flush queues
    const double systime = base_.printer->reactor().monotonic();
    const double nextTime =
        base_.mcu->estimatedPrintTime(systime) + 0.020;
    co_await setReg(kMpuRegSmplrtDiv, 0x00,
                    base_.mcu->printTimeToClock(nextTime));
    co_await setReg(kMpuRegConfig, kMpuSetConfig);
    co_await setReg(kMpuRegAccelConfig, kMpuSetAccelConfig);
    co_await setReg(kMpuRegAccelConfig2, kMpuSetAccelConfig2);
    co_await setReg(kMpuRegFifoEn, kMpuSetDisableFifo);
    co_await setReg(kMpuRegUserCtrl, kMpuSetUserFifoReset);
    co_await setReg(kMpuRegUserCtrl, kMpuSetUserFifoEn);
    co_await readReg(kMpuRegIntStatus); // clear FIFO overflow flag
    const int64_t restTicks =
        base_.mcu->secondsToClock(4. / base_.dataRate);
    base_.queryCmd->send({pi(base_.oid), pi(restTicks)});
    co_await setReg(kMpuRegFifoEn, kMpuSetEnableFifo);
    base_.printer->log(std::format("MPU9250 starting '{}' measurements",
                                   base_.name));
    co_await base_.ffreader->noteStart();
    base_.lastErrorCount = 0;
    co_return;
}

Task<void> Mpu9250::finishMeasurements()
{
    co_await setReg(kMpuRegFifoEn, kMpuSetDisableFifo);
    base_.queryCmd->send({pi(base_.oid), pi(0)});
    base_.ffreader->noteEnd();
    base_.printer->log(std::format("MPU9250 finished '{}' measurements",
                                   base_.name));
    co_await setReg(kMpuRegPwrMgmt1, kMpuSetPwrMgmt1Sleep);
    co_await setReg(kMpuRegPwrMgmt2, kMpuSetPwrMgmt2Off);
    co_return;
}

Task<StatusMap> Mpu9250::processBatch(double /*eventtime*/)
{
    auto samples = co_await base_.ffreader->pullSamples();
    std::vector<AccelSample> out;
    convertSamples(samples, out);
    co_return AccelChipBase::batchResult(
        out, base_.lastErrorCount, base_.ffreader->getLastOverflows());
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerAccelSensorModules(ModuleRegistry& registry)
{
    // Upstream registers load_config AND load_config_prefix for every
    // accel chip (bare [adxl345] and [adxl345 name] both construct the
    // same object), so both factories get the same lambda.
    auto adxl345 = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        return std::make_shared<Adxl345>(config);
    };
    registry.registerModule("adxl345", ModuleKind::PrefixRequired,
                            adxl345, adxl345);
    auto bmi160 = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        return std::make_shared<Bmi160>(config);
    };
    registry.registerModule("bmi160", ModuleKind::PrefixRequired,
                            bmi160, bmi160);
    auto icm20948 = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        return std::make_shared<Icm20948>(config);
    };
    registry.registerModule("icm20948", ModuleKind::PrefixRequired,
                            icm20948, icm20948);
    auto lis2dw = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        return std::make_shared<Lis2dw>(config, Lis2dw::kLis2dwType);
    };
    registry.registerModule("lis2dw", ModuleKind::PrefixRequired,
                            lis2dw, lis2dw);
    auto lis3dh = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        return std::make_shared<Lis2dw>(config, Lis2dw::kLis3dhType);
    };
    registry.registerModule("lis3dh", ModuleKind::PrefixRequired,
                            lis3dh, lis3dh);
    auto mpu9250 = [](ConfigWrapper& config)
        -> std::shared_ptr<PrinterObject> {
        return std::make_shared<Mpu9250>(config);
    };
    registry.registerModule("mpu9250", ModuleKind::PrefixRequired,
                            mpu9250, mpu9250);
}

} // namespace tether::klipper::host
