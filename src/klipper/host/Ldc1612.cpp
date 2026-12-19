// SPDX-License-Identifier: Apache-2.0 OR MIT
// Ldc1612.cpp — KLIPPY-065 master port of klippy/extras/ldc1612.py
// (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb).
//
// Port notes:
//   - Upstream read_reg/set_reg are blocking i2c calls; here they are
//     coroutines (Task) awaited inside startMeasurements and the
//     LDC_CALIBRATE_DRIVE_CURRENT command body.
//   - DriveCurrentCalibrate is folded into Ldc1612 (driveCur_ member +
//     mux command registration in the ctor), matching upstream's
//     per-sensor LDC_CALIBRATE_DRIVE_CURRENT CHIP <name> command.
//   - The mux endpoint (ldc1612/dump_ldc1612) mirrors upstream's
//     batch_bulk.add_mux_endpoint registration.

#include <cmath>
#include <cstdint>
#include <format>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Ldc1612.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

namespace tether::klipper::host {
namespace {

/// upstream struct.unpack('>I') — big-endian uint32.
std::vector<int64_t> unpackBeU32(const uint8_t* data)
{
    const uint64_t v = (uint64_t(data[0]) << 24) |
                       (uint64_t(data[1]) << 16) |
                       (uint64_t(data[2]) << 8) | uint64_t(data[3]);
    return {static_cast<int64_t>(v)};
}

protocol::ParamValue lpi(int64_t v)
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

/// Upstream mcu.get_enumerations() — {enum_name: {key: value}} with
/// range-enum expansion (msgproto.fill_enumerations).  Same local copy
/// as CS1237Sensor.cpp / AdcSensorModules.cpp.
std::map<std::string, int64_t> mcuEnumerations(Mcu& mcu,
                                             const std::string& name)
{
    std::map<std::string, int64_t> out;
    for (const auto& e : mcu.serial().enumerations()) {
        if (e.name != name)
            continue;
        for (const auto& entry : e.entries) {
            if (entry.count <= 1) {
                out[entry.key] = static_cast<int64_t>(entry.start);
                continue;
            }
            // Range enum: strip trailing digits of key for the root.
            std::string key = entry.key;
            size_t rootLen = key.size();
            while (rootLen > 0 &&
                   std::isdigit(static_cast<unsigned char>(
                       key[rootLen - 1])))
                --rootLen;
            const std::string root = key.substr(0, rootLen);
            int64_t startEnum = 0;
            if (rootLen != key.size()) {
                auto it = out.find(root);
                if (it != out.end())
                    startEnum = it->second;
            }
            out[key] = startEnum + entry.start;
        }
    }
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// Ldc1612
// ---------------------------------------------------------------------------

Ldc1612::Ldc1612(ConfigWrapper& config, Ldc1612Calibration* calibration)
    : printer_(config.getPrinter()), configName_(config.getName()),
      name_(advLastWord(config.getName())),
      calibration_(calibration),
      batchBulk_(*printer_,
                 [this](double et) { return processBatch(et); },
                 [this]() { return startMeasurements(); },
                 [this]() { return finishMeasurements(); },
                 kLdc1612BatchUpdates)
{
    // DriveCurrentCalibrate's config option (upstream reads it in its
    // own ctor before LDC1612 continues).
    driveCur_ = static_cast<int>(
        config.getIntOr("reg_drive_current", kLdc1612DriveCur, 0, 31)
            .value_or(kLdc1612DriveCur));

    i2c_ = mcuI2cFromConfig(config, kLdc1612Addr, 400000);
    mcu_ = &i2c_->getMcu();
    oid_ = mcu_->createOid();

    clockFreq_ = static_cast<int>(
        config.getIntOr("frequency", kLdc1612DefaultFreq, 2000000,
                        40000000)
            .value_or(kLdc1612DefaultFreq));
    const double maxSensorHz =
        config.getFloatOr("max_sensor_hz", 5000000., 3000000.,
                          20000000.)
            .value_or(5000000.);
    sensorDiv_ = static_cast<int>(
        std::ceil(4. * maxSensorHz / clockFreq_));
    freqConv_ = static_cast<double>(clockFreq_ * sensorDiv_) /
                double(int64_t{1} << 28);

    if (calibration_ != nullptr) {
        const auto [calFreqs, calZpos] = calibration_->getCalibration();
        double maxFreq = 0.;
        for (double f : calFreqs)
            maxFreq = std::max(maxFreq, f);
        if (maxFreq > maxSensorHz) {
            if (auto pconfig = advLookupConfigFile(*printer_))
                pconfig->runtimeWarning(std::format(
                    "ldc1612 {}: Should set 'max_sensor_hz' to at least {}",
                    name_, static_cast<int>(std::ceil(maxFreq))));
        }
    }

    // intb_pin must be on the same MCU.
    const std::optional<std::string> intbPin =
        config.getOr("intb_pin", std::nullopt);
    if (intbPin.has_value()) {
        PrinterPins* ppins = advLookupPins(printer_);
        if (!ppins)
            throw ConfigError("pins object not available");
        const PinParams pinParams = ppins->lookupPin(*intbPin);
        if (pinParams.chip != mcu_)
            throw ConfigError("ldc1612 intb_pin must be on same mcu");
        mcu_->addConfigCmd(std::format(
            "config_ldc1612_with_intb oid={} i2c_oid={} intb_pin={}",
            oid_, i2c_->getOid(), pinParams.pin));
    } else {
        mcu_->addConfigCmd(std::format(
            "config_ldc1612 oid={} i2c_oid={}", oid_, i2c_->getOid()));
    }
    mcu_->addConfigCmd(std::format("query_ldc1612 oid={} rest_ticks=0",
                                   oid_),
                       false, true);
    mcu_->registerConfigCallback([this] { buildConfig(); });

    // Bulk sample message reading.
    const double chipSmooth = dataRate_ * kLdc1612BatchUpdates * 2.;
    ffreader_ = std::make_unique<FixedFreqReader>(
        *mcu_, chipSmooth, 4 /* ">I" */, unpackBeU32);

    // Upstream DriveCurrentCalibrate mux command.
    if (auto* gcode = advLookupGcode(*printer_)) {
        gcode->registerMuxCommand(
            "LDC_CALIBRATE_DRIVE_CURRENT", "CHIP", name_,
            [this](GcodeCommand& gcmd) {
                auto durable = advDurableGcmd(*advLookupGcode(*printer_),
                                              gcmd);
                pendingTasks_.push_back(advRunGuarded(
                    cmdCalibrateDriveCurrent(durable), *printer_,
                    *advLookupGcode(*printer_),
                    "LDC_CALIBRATE_DRIVE_CURRENT"));
            },
            "Calibrate LDC1612 DRIVE_CURRENT register");
    }

    // Upstream: batch_bulk.add_mux_endpoint("ldc1612/dump_ldc1612",
    // "sensor", self.name, {'header': hdr}).
    StatusList header;
    header.items.push_back(statusString("time"));
    header.items.push_back(statusString("frequency"));
    header.items.push_back(statusString("z"));
    StatusMap apiResp;
    apiResp.items["header"] = statusArray(std::move(header));
    batchBulk_.addMuxEndpoint("ldc1612/dump_ldc1612", "sensor", name_,
                              std::move(apiResp));
}

void Ldc1612::setupTriggerAnalog(int triggerAnalogOid)
{
    mcu_->addConfigCmd(std::format(
        "ldc1612_attach_trigger_analog oid={} trigger_analog_oid={}",
        oid_, triggerAnalogOid), true);
}

void Ldc1612::buildConfig()
{
    const uint32_t cmdQueue = i2c_->getCommandQueue();
    queryLdc1612Cmd_ = mcu_->lookupCommand(
        "query_ldc1612 oid=%c rest_ticks=%u", cmdQueue);
    ffreader_->setupQueryCommand("query_status_ldc1612 oid=%c", oid_,
                                 cmdQueue);
    // Upstream: errors = get_enumerations().get("ldc1612_error:", {})
    // then inverted {v: k}.
    for (const auto& [key, value] :
         mcuEnumerations(*mcu_, "ldc1612_error:"))
        sensorErrors_[value] = key;
}

Task<int> Ldc1612::readReg(int reg)
{
    if (mcu_->isFileoutput())
        co_return 0;
    const ResponseParams params =
        co_await i2c_->i2cRead({static_cast<uint8_t>(reg)}, 2);
    co_return (static_cast<int>(respByte(params, 0)) << 8) |
               static_cast<int>(respByte(params, 1));
}

Task<void> Ldc1612::setReg(int reg, int val, int64_t minClock)
{
    co_await i2c_->i2cWriteAsync(
        {static_cast<uint8_t>(reg),
         static_cast<uint8_t>((val >> 8) & 0xff),
         static_cast<uint8_t>(val & 0xff)},
        minClock);
}

std::string Ldc1612::lookupSensorError(int errorCode)
{
    auto it = sensorErrors_.find(errorCode);
    if (it == sensorErrors_.end())
        return "Unknown ldc1612 error";
    return it->second;
}

StatusMap Ldc1612::getStatus(double /*eventtime*/)
{
    StatusMap status;
    status.items["data_rate"] = statusDouble(dataRate_);
    status.items["last_error_count"] = statusInt(lastErrorCount_);
    status.items["overflows"] =
        statusInt(ffreader_ ? ffreader_->getLastOverflows() : 0);
    return status;
}

void Ldc1612::convertSamples(std::vector<BulkSample>& samples)
{
    std::map<std::string, int> errors;
    auto logOnce = [&errors](const std::string& msg) {
        errors[msg] += 1;
    };
    size_t count = 0;
    for (BulkSample& s : samples) {
        const int64_t val = s.values.empty() ? 0 : s.values[0];
        const int64_t mv = val & 0x0fffffff;
        if (val > 0x03ffffff || val == 0x0) {
            lastErrorCount_++;
            if (((val >> 16) & 0xffff) == 0xffff) {
                // Encoded error from sensor_ldc1612.c
                logOnce(lookupSensorError(static_cast<int>(val & 0xffff)));
                continue;
            }
            const int errorBits = static_cast<int>((val >> 28) & 0x0f);
            if ((errorBits & 0x8) || mv == 0x0000000)
                logOnce("Frequency under valid range");
            if ((errorBits & 0x4) || mv > 0x3ffffff) {
                logOnce(std::string("Frequency over valid ") +
                        ((errorBits & 0x4) ? "hard" : "soft") + " range");
            }
            if (errorBits & 0x2)
                logOnce("Conversion Watchdog timeout");
            if (errorBits & 0x1)
                logOnce("Amplitude Low/High warning");
        }
        // upstream: (round(ptime,6), round(freq_conv*mv,3), 999.9)
        // BulkSample values are int64 — store milli-units so the z
        // placeholder (999.9) and applyCalibration round-trips stay
        // exact; processBatch converts back to doubles.
        s.time = advPyRound(s.time, 6);
        s.values = {
            static_cast<int64_t>(
                std::llround(freqConv_ * mv * 1000.)),
            int64_t{999900}};
        count++;
    }
    samples.resize(count);
    for (const auto& [msg, n] : errors)
        printer_->log(std::format("{}: {} ({})", name_, msg, n));
}

Task<void> Ldc1612::startMeasurements()
{
    // In case of miswiring, testing LDC1612 device ID prevents treating
    // noise or wrong signal as a correctly initialized device.
    const int manufId = co_await readReg(kLdcRegManufacturerId);
    const int devId = co_await readReg(kLdcRegDeviceId);
    if ((manufId != kLdc1612ManufId || devId != kLdc1612DevId) &&
        !mcu_->isFileoutput())
        throw CommandError(std::format(
            "Invalid ldc1612 id (got {:x},{:x} vs {:x},{:x}).\n"
            "This is generally indicative of connection problems\n"
            "(e.g. faulty wiring) or a faulty ldc1612 chip.",
            manufId, devId, kLdc1612ManufId, kLdc1612DevId));

    const double rcount0 = clockFreq_ / (16. * dataRate_);
    co_await setReg(kLdcRegRCount0, static_cast<int>(rcount0 + 0.5));
    co_await setReg(kLdcRegOffset0, 0);
    co_await setReg(kLdcRegSettleCount0,
                    static_cast<int>(kLdc1612SettleTime * clockFreq_ /
                                         16. +
                                     .5));
    co_await setReg(kLdcRegClockDividers0, (sensorDiv_ << 12) | 1);
    co_await setReg(kLdcRegErrorConfig, (0x1f << 11) | 1);
    co_await setReg(kLdcRegMuxConfig, 0x0208 | kLdc1612Deglitch);
    co_await setReg(kLdcRegConfig,
                    0x001 | (1 << 12) | (1 << 10) | (1 << 9));
    co_await setReg(kLdcRegDriveCurrent0, driveCur_ << 11);

    const int64_t restTicks = mcu_->secondsToClock(0.5 / dataRate_);
    queryLdc1612Cmd_->send({lpi(oid_), lpi(restTicks)});
    printer_->log(std::format("LDC1612 starting '{}' measurements",
                              name_));
    co_await ffreader_->noteStart();
    lastErrorCount_ = 0;
}

Task<void> Ldc1612::finishMeasurements()
{
    queryLdc1612Cmd_->sendWaitAck({lpi(oid_), lpi(0)});
    ffreader_->noteEnd();
    printer_->log(std::format("LDC1612 finished '{}' measurements",
                              name_));
    co_return;
}

Task<StatusMap> Ldc1612::processBatch(double /*eventtime*/)
{
    auto samples = co_await ffreader_->pullSamples();
    convertSamples(samples);
    if (samples.empty())
        co_return StatusMap{};
    if (calibration_ != nullptr)
        calibration_->applyCalibration(samples);
    StatusMap res;
    StatusList data;
    for (const auto& s : samples) {
        StatusList row;
        row.items.push_back(statusDouble(s.time));
        // values[0] = freq*1000 rounded, values[1] = z*1000 rounded.
        if (s.values.size() > 0)
            row.items.push_back(statusDouble(s.values[0] / 1000.));
        else
            row.items.push_back(statusNull());
        if (s.values.size() > 1)
            row.items.push_back(statusDouble(s.values[1] / 1000.));
        else
            row.items.push_back(statusDouble(999.9));
        data.items.push_back(statusArray(std::move(row)));
    }
    res.items["data"] = statusArray(std::move(data));
    res.items["errors"] = statusInt(lastErrorCount_);
    res.items["overflows"] = statusInt(ffreader_->getLastOverflows());
    co_return res;
}

Task<void> Ldc1612::cmdCalibrateDriveCurrent(
    std::shared_ptr<GcodeCommand> gcmd)
{
    // Upstream DriveCurrentCalibrate.cmd_LDC_CALIBRATE.
    auto inProgress = std::make_shared<bool>(true);
    batchBulk_.addClient(
        [inProgress](const StatusMap&) { return *inProgress; });
    PrinterObject* th = printer_->lookupObject("toolhead", nullptr).get();
    if (th) {
        th->dwell(0.100);
        th->waitMoves();
    }
    const int oldConfig = co_await readReg(kLdcRegConfig);
    co_await setReg(kLdcRegConfig, 0x001 | (1 << 9));
    if (th) {
        th->waitMoves();
        th->dwell(0.100);
        th->waitMoves();
    }
    const int regDriveCurrent0 = co_await readReg(kLdcRegDriveCurrent0);
    co_await setReg(kLdcRegConfig, oldConfig);
    *inProgress = false;

    const int driveCur = (regDriveCurrent0 >> 6) & 0x1f;
    gcmd->responder()->respondInfo(std::format(
        "{}: reg_drive_current: {}\n"
        "The SAVE_CONFIG command will update the printer config file\n"
        "with the above and restart the printer.",
        configName_, driveCur));
    if (auto pconfig = advLookupConfigFile(*printer_))
        pconfig->set(configName_, "reg_drive_current",
                     std::format("{}", driveCur));
    co_return;
}

} // namespace tether::klipper::host
