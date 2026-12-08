// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file EnvSensorModules.cpp
 * @brief KLIPPY-068 — host port of klippy/extras/{aht10,bme280,htu21d,
 *        sht3x,lm75,ds18b20}.py (pinned Klipper commit ce7002b).
 *
 * These are upstream load_config singletons (sections [aht10],
 * [bme280], [htu21d], [sht3x], [lm75], [ds18b20] in
 * temperature_sensors.cfg) that register sensor_type factories on the
 * 'heaters' object.  Sensor instances are built from the *heater's*
 * config section and self-register "<module> <name>" objects.
 *
 * Upstream reactor.pause() inside the sample/init coroutines maps to
 * co_await sleepUntil (same pattern as AdcSensorModules.cpp); the
 * timer callback spawns a Task that re-arms the sample timer.
 */

#include "tether/klipper/host/EnvSensorModules.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <format>
#include <set>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"

namespace tether::klipper::host {

namespace {

/// config.get_name().split()[-1].
std::string lastWord(const std::string& section)
{
    const size_t pos = section.find_last_of(" \t");
    return pos == std::string::npos ? section
                                    : section.substr(pos + 1);
}

/// Extract raw bytes from an i2c response 'response' field.
std::vector<uint8_t> responseBytes(const ResponseParams& params)
{
    auto it = params.items.find("response");
    if (it == params.items.end())
        return {};
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return {s->begin(), s->end()};
    return {};
}

int64_t paramInt(const ResponseParams& params, const std::string& name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return 0;
    if (const auto* v = std::get_if<int64_t>(&it->second.data))
        return *v;
    if (const auto* v = std::get_if<double>(&it->second.data))
        return static_cast<int64_t>(*v);
    return 0;
}

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// Coroutine sleep until an absolute reactor monotonic time
/// (upstream reactor.pause(waketime) yield point).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

/// Upstream printer.load_object(config, "heaters").
PrinterHeaters* loadHeatersObj(ConfigWrapper& config)
{
    auto obj = config.getPrinter()->loadObject(config, "heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(obj.get());
    if (!pheaters)
        throw ConfigError("heaters object not available");
    return pheaters;
}

/// Upstream mcu.get_printer_mcu(printer, name): 'mcu' or 'mcu <name>'.
Mcu* lookupPrinterMcu(Printer* printer, const std::string& name)
{
    if (!printer)
        return nullptr;
    const std::string objName = (name == "mcu") ? "mcu" : "mcu " + name;
    auto obj = printer->lookupObject(objName, nullptr);
    return dynamic_cast<Mcu*>(obj.get());
}

// -- bme280.py module-level helpers ---------------------------------------

int64_t getTwosComplement(int64_t val, int bitSize)
{
    if (val & (int64_t{1} << (bitSize - 1)))
        val -= int64_t{1} << bitSize;
    return val;
}

int64_t getUnsignedShort(const std::vector<uint8_t>& bits, size_t off = 0)
{
    return (static_cast<int64_t>(bits.at(off + 1)) << 8) |
           bits.at(off);
}

int64_t getSignedShort(const std::vector<uint8_t>& bits, size_t off = 0)
{
    return getTwosComplement(getUnsignedShort(bits, off), 16);
}

int64_t getSignedByte(const std::vector<uint8_t>& bits, size_t off = 0)
{
    return getTwosComplement(bits.at(off), 8);
}

int64_t getUnsignedShortMsb(const std::vector<uint8_t>& bits,
                            size_t off = 0)
{
    return (static_cast<int64_t>(bits.at(off)) << 8) | bits.at(off + 1);
}

int64_t getSignedShortMsb(const std::vector<uint8_t>& bits,
                          size_t off = 0)
{
    return getTwosComplement(getUnsignedShortMsb(bits, off), 16);
}

std::map<std::string, int> bme280Regs()
{
    return {{"RESET", 0xE0},   {"CTRL_HUM", 0xF2}, {"STATUS", 0xF3},
            {"CTRL_MEAS", 0xF4}, {"CONFIG", 0xF5},  {"PRESSURE_MSB", 0xF7},
            {"PRESSURE_LSB", 0xF8}, {"PRESSURE_XLSB", 0xF9},
            {"TEMP_MSB", 0xFA}, {"TEMP_LSB", 0xFB}, {"TEMP_XLSB", 0xFC},
            {"HUM_MSB", 0xFD}, {"HUM_LSB", 0xFE},   {"CAL_1", 0x88},
            {"CAL_2", 0xE1}};
}

std::map<std::string, int> bmp388Regs()
{
    return {{"CMD", 0x7E},     {"STATUS", 0x03},   {"PWR_CTRL", 0x1B},
            {"OSR", 0x1C},     {"ORD", 0x1D},      {"INT_CTRL", 0x19},
            {"CAL_1", 0x31},   {"TEMP_MSB", 0x09}, {"TEMP_LSB", 0x08},
            {"TEMP_XLSB", 0x07}, {"PRESS_MSB", 0x06},
            {"PRESS_LSB", 0x05}, {"PRESS_XLSB", 0x04}};
}

std::map<std::string, int> bme680Regs()
{
    return {{"RESET", 0xE0},   {"CTRL_HUM", 0x72}, {"CTRL_GAS_1", 0x71},
            {"CTRL_GAS_0", 0x70}, {"GAS_WAIT_0", 0x64},
            {"RES_HEAT_0", 0x5A}, {"IDAC_HEAT_0", 0x50}, {"STATUS", 0x73},
            {"EAS_STATUS_0", 0x1D}, {"CTRL_MEAS", 0x74},
            {"CONFIG", 0x75}, {"GAS_R_LSB", 0x2B}, {"GAS_R_MSB", 0x2A},
            {"PRESSURE_MSB", 0x1F}, {"PRESSURE_LSB", 0x20},
            {"PRESSURE_XLSB", 0x21}, {"TEMP_MSB", 0x22},
            {"TEMP_LSB", 0x23}, {"TEMP_XLSB", 0x24}, {"HUM_MSB", 0x25},
            {"HUM_LSB", 0x26}, {"CAL_1", 0x88}, {"CAL_2", 0xE1},
            {"RES_HEAT_VAL", 0x00}, {"RES_HEAT_RANGE", 0x02},
            {"RANGE_SWITCHING_ERROR", 0x04}};
}

std::map<std::string, int> bmp180Regs()
{
    return {{"RESET", 0xE0},   {"CAL_1", 0xAA},   {"CTRL_MEAS", 0xF4},
            {"REG_MSB", 0xF6}, {"REG_LSB", 0xF7}, {"CRV_TEMP", 0x2E},
            {"CRV_PRES", 0x34}};
}

/// Upstream BME680_GAS_CONSTANTS.
const std::map<int, std::pair<double, double>>& bme680GasConstants()
{
    static const std::map<int, std::pair<double, double>> m = {
        {0, {1., 8000000.}},   {1, {1., 4000000.}},
        {2, {1., 2000000.}},   {3, {1., 1000000.}},
        {4, {1., 499500.4995}}, {5, {0.99, 248262.1648}},
        {6, {1., 125000.}},    {7, {0.992, 63004.03226}},
        {8, {1., 31281.28128}}, {9, {1., 15625.}},
        {10, {0.998, 7812.5}}, {11, {0.995, 3906.25}},
        {12, {1., 1953.125}},  {13, {0.99, 976.5625}},
        {14, {1., 488.28125}}, {15, {1., 244.140625}}};
    return m;
}

/// Upstream BME_CHIPS.
const std::map<int, std::string>& bmeChips()
{
    static const std::map<int, std::string> m = {
        {0x58, "BMP280"}, {0x60, "BME280"}, {0x61, "BME680"},
        {0x55, "BMP180"}, {0x50, "BMP388"}};
    return m;
}

} // namespace

// ---------------------------------------------------------------------------
// EnvSensorBase
// ---------------------------------------------------------------------------

EnvSensorBase::EnvSensorBase(ConfigWrapper& config,
                             const std::string& objectPrefix,
                             bool connectOnStart)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
    , name_(lastWord(config.getName()))
    , objectName_(objectPrefix + " " + name_)
{
    sampleTimer_ = reactor_->registerTimer(
        [this](double eventtime) -> double {
            return sampleEvent(eventtime);
        },
        Reactor::NEVER);
    if (connectOnStart) {
        printer_->registerEventHandler(
            "klippy:connect",
            [this](const EventArgs&) -> StatusValue {
                initTask_ = initRoutine();
                return statusNull();
            });
    }
}

double EnvSensorBase::sampleEvent(double /*eventtime*/)
{
    // One-shot: the coroutine re-arms the timer when done (upstream the
    // _sample_* callback returns the next waketime).
    sampleTask_ = sampleRoutine();
    return Reactor::NEVER;
}

Task<void> EnvSensorBase::initRoutine()
{
    try {
        co_await initSensor();
    } catch (const std::exception& e) {
        // Upstream lets connect-time init errors propagate to klippy's
        // connect error path; host2 logs and leaves the sensor idle.
        if (printer_)
            printer_->log(std::string("env sensor init failed: ") +
                          e.what());
        co_return;
    }
    if (reactor_ && sampleTimer_)
        reactor_->updateTimer(sampleTimer_, Reactor::NOW);
    co_return;
}

Task<void> EnvSensorBase::sampleRoutine()
{
    double next = Reactor::NEVER;
    try {
        next = co_await sampleOnce();
    } catch (const std::exception& e) {
        // Upstream each _sample_* wraps reads in except Exception ->
        // temp/humidity=0 + NEVER; this is the safety net for errors
        // thrown outside those blocks (e.g. coroutine transport).
        if (printer_)
            printer_->log(std::string("env sensor sample error: ") +
                          e.what());
        temp_ = 0.;
        humidity_ = 0.;
        next = Reactor::NEVER;
    }
    if (next != Reactor::NEVER && reactor_ && sampleTimer_)
        reactor_->updateTimer(sampleTimer_, next);
    co_return;
}

void EnvSensorBase::setupMinMax(double minTemp, double maxTemp)
{
    minTemp_ = minTemp;
    maxTemp_ = maxTemp;
}

void EnvSensorBase::reportCallback(double measuredTime)
{
    if (callback_ && mcu_)
        callback_(mcu_->estimatedPrintTime(measuredTime), temp_);
}

void EnvSensorBase::registerObject(
    const std::shared_ptr<PrinterObject>& self)
{
    printer_->addObject(objectName_, self);
}

StatusMap EnvSensorBase::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["temperature"] =
        statusDouble(std::round(temp_ * 100.) / 100.);
    fillExtraStatus(res);
    return res;
}

Task<std::vector<uint8_t>> EnvSensorBase::i2cReadBytes(
    const std::vector<uint8_t>& write, uint32_t readLen, bool retry)
{
    auto params = co_await i2c_->i2cRead(write, readLen, retry);
    co_return responseBytes(params);
}

void EnvSensorBase::i2cWriteBytes(const std::vector<uint8_t>& data)
{
    i2c_->i2cWrite(data);
}

// Header declares sampleEvent/initRoutine/sampleRoutine as private
// helpers — they are defined here; declarations live in the header's
// protected section via the Task members.  (See header note.)

// ---------------------------------------------------------------------------
// aht10.py
// ---------------------------------------------------------------------------

namespace aht10 {
const std::vector<uint8_t>& cmdMeasure()
{
    static const std::vector<uint8_t> v = {0xAC, 0x33, 0x00};
    return v;
}
const std::vector<uint8_t>& cmdReset()
{
    static const std::vector<uint8_t> v = {0xBA};
    return v;
}
const std::vector<uint8_t>& cmdInitAht1x()
{
    static const std::vector<uint8_t> v = {0xE1, 0x08, 0x00};
    return v;
}
const std::vector<uint8_t>& cmdInitAht2x()
{
    static const std::vector<uint8_t> v = {0xBE, 0x08, 0x00};
    return v;
}
} // namespace aht10

AhtSensor::AhtSensor(ConfigWrapper& config, const std::string& model)
    : EnvSensorBase(config, "aht10")
    , model_(model)
{
    i2c_ = mcuI2cFromConfig(config, aht10::kI2cAddr, 100000);
    mcu_ = &i2c_->getMcu();
    reportTime_ = static_cast<double>(
        config.getIntOr("aht10_report_time", 30, 5).value_or(30));
}

// Model-specific init (upstream _send_init).
namespace {
struct AhtInitOp {
    const std::vector<uint8_t>* cmd = nullptr;
    double delay = 0.;
};
AhtInitOp ahtInitFor(const std::string& model)
{
    if (model == "aht1x")
        return {&aht10::cmdInitAht1x(), 0.040};
    if (model == "aht2x")
        return {&aht10::cmdInitAht2x(), 0.100};
    return {nullptr, 0.100}; // aht3x: wait for auto-calibration
}
} // namespace

Task<void> AhtSensor::sendInit()
{
    const AhtInitOp op = ahtInitFor(model_);
    if (op.cmd)
        i2cWriteBytes(*op.cmd);
    if (op.delay > 0.)
        co_await sleepUntil(*reactor_, reactor_->monotonic() + op.delay);
    co_return;
}

Task<void> AhtSensor::softReset()
{
    if (printer_)
        printer_->log(std::format("{} {}: performing soft reset",
                                  model_, name_));
    i2cWriteBytes(aht10::cmdReset());
    co_await sleepUntil(*reactor_, reactor_->monotonic() + 0.020);
    co_return;
}

Task<void> AhtSensor::initSensor()
{
    co_await sendInit();
    initSent_ = true;
    if (co_await makeMeasurement()) {
        if (!isCalibrated_ && printer_) {
            printer_->log(std::format(
                "{} {}: not calibrated, possible OTP fault", model_,
                name_));
        }
        if (printer_) {
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          "%s %s: successfully initialized, "
                          "initial temp: %.3f, humidity: %.3f",
                          model_.c_str(), name_.c_str(), temp_,
                          humidity_);
            printer_->log(buf);
        }
    }
    co_return;
}

Task<bool> AhtSensor::makeMeasurement()
{
    if (!initSent_)
        co_return false;

    bool isBusy = true;
    int cycles = 0;
    try {
        while (isBusy) {
            // Check if we're constantly busy -> soft-reset + warn.
            if (isBusy && cycles > aht10::kMaxBusyCycles) {
                if (printer_) {
                    printer_->log(std::format(
                        "{} {}: device reported busy after {} cycles, "
                        "resetting device",
                        model_, name_, aht10::kMaxBusyCycles));
                }
                co_await softReset();
                co_return false;
            }
            ++cycles;
            i2cWriteBytes(aht10::cmdMeasure());
            // Wait 110ms after first read, 75ms minimum.
            co_await sleepUntil(*reactor_,
                                reactor_->monotonic() + .110);
            auto resp = co_await i2cReadBytes({}, 6);
            if (resp.size() < 6) {
                if (printer_) {
                    printer_->log(std::format(
                        "{} {}: received bytes less than expected:"
                        " got {}, need 6",
                        model_, name_, resp.size()));
                }
                continue;
            }
            isCalibrated_ = (resp[0] & aht10::kStatusCalibrated) != 0;
            isBusy = (resp[0] & aht10::kStatusBusy) != 0;
            if (!isBusy) {
                // Parse temperature: 20 bits starting at data[3]
                // (low nibble).
                const int64_t tempRaw =
                    ((resp[3] & 0x0F) << 16) | (resp[4] << 8) | resp[5];
                temp_ = (tempRaw * 200.0) / 1048576.0 - 50.0;
                // Parse humidity: 20 bits starting at data[1].
                const int64_t humRaw =
                    ((resp[1] << 16) | (resp[2] << 8) | resp[3]) >> 4;
                humidity_ = static_cast<int>(humRaw * 100 / 1048576);
                if (humidity_ > 100)
                    humidity_ = 100;
                else if (humidity_ < 0)
                    humidity_ = 0;
            }
        }
    } catch (const std::exception& e) {
        if (printer_) {
            printer_->log(std::format(
                "{} {}: exception encountered reading data: {}", model_,
                name_, e.what()));
        }
        co_return false;
    }
    if (isBusy)
        co_return false;
    co_return true;
}

Task<double> AhtSensor::sampleOnce()
{
    if (!co_await makeMeasurement()) {
        temp_ = humidity_ = .0;
        co_return Reactor::NEVER;
    }
    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        std::string label = model_;
        std::transform(label.begin(), label.end(), label.begin(),
                       [](unsigned char c) {
                           return static_cast<char>(std::toupper(c));
                       });
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "%s temperature %.1f outside range of %.1f:%.1f",
                      label.c_str(), temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + reportTime_;
}

void AhtSensor::fillExtraStatus(StatusMap& res)
{
    // Upstream: 'humidity': self.humidity (int).
    res.items["humidity"] = statusInt(static_cast<int64_t>(humidity_));
}

std::shared_ptr<AhtSensor> aht1xCreate(ConfigWrapper& config)
{
    return std::make_shared<AhtSensor>(config, "aht1x");
}
std::shared_ptr<AhtSensor> aht2xCreate(ConfigWrapper& config)
{
    return std::make_shared<AhtSensor>(config, "aht2x");
}
std::shared_ptr<AhtSensor> aht3xCreate(ConfigWrapper& config)
{
    return std::make_shared<AhtSensor>(config, "aht3x");
}

// ---------------------------------------------------------------------------
// bme280.py
// ---------------------------------------------------------------------------

namespace {
constexpr double kBmeReportTime = 0.8;
constexpr int kBmeStatusMeasuring = 1 << 3;
constexpr int kBmeStatusImUpdate = 1;
constexpr int kBmeMode = 1;
constexpr int kBmeModePeriodic = 3;
constexpr int kBmeRunGas = 1 << 4;
constexpr int kBmeNbConv0 = 0;
constexpr int kBmeEasNewData = 1 << 7;
constexpr int kBmeGasInProgress = 1 << 6;
constexpr int kBmeMeasureInProgress = 1 << 5;
constexpr int kBmeResetChipValue = 0xB6;

std::map<std::string, double> readCalBme280(
    const std::vector<uint8_t>& c1)
{
    std::map<std::string, double> dig;
    dig["T1"] = getUnsignedShort(c1, 0);
    dig["T2"] = getSignedShort(c1, 2);
    dig["T3"] = getSignedShort(c1, 4);
    dig["P1"] = getUnsignedShort(c1, 6);
    dig["P2"] = getSignedShort(c1, 8);
    dig["P3"] = getSignedShort(c1, 10);
    dig["P4"] = getSignedShort(c1, 12);
    dig["P5"] = getSignedShort(c1, 14);
    dig["P6"] = getSignedShort(c1, 16);
    dig["P7"] = getSignedShort(c1, 18);
    dig["P8"] = getSignedShort(c1, 20);
    dig["P9"] = getSignedShort(c1, 22);
    return dig;
}

std::map<std::string, double> readCalBmp388(
    const std::vector<uint8_t>& c1)
{
    std::map<std::string, double> dig;
    dig["T1"] = getUnsignedShort(c1, 0) / 0.00390625;
    dig["T2"] = getUnsignedShort(c1, 2) / 1073741824.0;
    dig["T3"] = getSignedByte(c1, 4) / 281474976710656.0;
    dig["P1"] = getSignedShort(c1, 5) - 16384;
    dig["P1"] /= 1048576.0;
    dig["P2"] = getSignedShort(c1, 7) - 16384;
    dig["P2"] /= 536870912.0;
    dig["P3"] = getSignedByte(c1, 9) / 4294967296.0;
    dig["P4"] = getSignedByte(c1, 10) / 137438953472.0;
    dig["P5"] = getUnsignedShort(c1, 11) / 0.125;
    dig["P6"] = getUnsignedShort(c1, 13) / 64.0;
    dig["P7"] = getSignedByte(c1, 15) / 256.0;
    dig["P8"] = getSignedByte(c1, 16) / 32768.0;
    dig["P9"] = getSignedShort(c1, 17);
    dig["P9"] /= 281474976710656.0;
    dig["P10"] = getSignedByte(c1, 19) / 281474976710656.0;
    dig["P11"] = getSignedByte(c1, 20);
    dig["P11"] /= 36893488147419103232.0;
    return dig;
}

std::map<std::string, double> readCalBme280Hum(
    const std::vector<uint8_t>& c1, const std::vector<uint8_t>& c2)
{
    auto dig = readCalBme280(c1);
    dig["H1"] = c1.at(25) & 0xFF;
    dig["H2"] = getSignedShort(c2, 0);
    dig["H3"] = c2.at(2) & 0xFF;
    dig["H4"] = getTwosComplement(
        (c2.at(3) << 4) | (c2.at(4) & 0x0F), 12);
    dig["H5"] = getTwosComplement(
        (c2.at(5) << 4) | ((c2.at(4) & 0xF0) >> 4), 12);
    dig["H6"] = getTwosComplement(c2.at(6), 8);
    return dig;
}

std::map<std::string, double> readCalBme680(
    const std::vector<uint8_t>& c1, const std::vector<uint8_t>& c2)
{
    std::map<std::string, double> dig;
    dig["T1"] = getUnsignedShort(c2, 8);
    dig["T2"] = getSignedShort(c1, 2);
    dig["T3"] = getSignedByte(c1, 4);
    dig["P1"] = getUnsignedShort(c1, 6);
    dig["P2"] = getSignedShort(c1, 8);
    dig["P3"] = c1.at(10);
    dig["P4"] = getSignedShort(c1, 12);
    dig["P5"] = getSignedShort(c1, 14);
    dig["P6"] = getSignedByte(c1, 17);
    dig["P7"] = getSignedByte(c1, 16);
    dig["P8"] = getSignedShort(c1, 20);
    dig["P9"] = getSignedShort(c1, 22);
    dig["P10"] = c1.at(24);
    dig["H1"] = getTwosComplement(
        (c2.at(2) << 4) | (c2.at(1) & 0x0F), 12);
    dig["H2"] = getTwosComplement(
        (c2.at(0) << 4) | ((c2.at(1) & 0xF0) >> 4), 12);
    dig["H3"] = getSignedByte(c2, 3);
    dig["H4"] = getSignedByte(c2, 4);
    dig["H5"] = getSignedByte(c2, 5);
    dig["H6"] = c2.at(6);
    dig["H7"] = getSignedByte(c2, 7);
    dig["G1"] = getSignedByte(c2, 12);
    dig["G2"] = getSignedShort(c2, 10);
    dig["G3"] = getSignedByte(c2, 13);
    return dig;
}

std::map<std::string, double> readCalBmp180(
    const std::vector<uint8_t>& c1)
{
    std::map<std::string, double> dig;
    dig["AC1"] = getSignedShortMsb(c1, 0);
    dig["AC2"] = getSignedShortMsb(c1, 2);
    dig["AC3"] = getSignedShortMsb(c1, 4);
    dig["AC4"] = getUnsignedShortMsb(c1, 6);
    dig["AC5"] = getUnsignedShortMsb(c1, 8);
    dig["AC6"] = getUnsignedShortMsb(c1, 10);
    dig["B1"] = getSignedShortMsb(c1, 12);
    dig["B2"] = getSignedShortMsb(c1, 14);
    dig["MB"] = getSignedShortMsb(c1, 16);
    dig["MC"] = getSignedShortMsb(c1, 18);
    dig["MD"] = getSignedShortMsb(c1, 20);
    return dig;
}
} // namespace

Bme280Sensor::Bme280Sensor(ConfigWrapper& config)
    : EnvSensorBase(config, "bme280",
                    !config.getPrinter()->startArgs().debugoutput
                         .has_value())
{
    i2c_ = mcuI2cFromConfig(config, 0x76, 100000);
    mcu_ = &i2c_->getMcu();
    iirFilter_ = static_cast<int>(
        config.getIntOr("bme280_iir_filter", 1).value_or(1));
    osTemp_ = static_cast<int>(
        config.getIntOr("bme280_oversample_temp", 2).value_or(2));
    osHum_ = static_cast<int>(
        config.getIntOr("bme280_oversample_hum", 2).value_or(2));
    osPres_ = static_cast<int>(
        config.getIntOr("bme280_oversample_pressure", 2).value_or(2));
    gasHeatTemp_ = static_cast<int>(
        config.getIntOr("bme280_gas_target_temp", 320).value_or(320));
    gasHeatDuration_ = static_cast<int>(
        config.getIntOr("bme280_gas_heat_duration", 150).value_or(150));
    if (printer_) {
        char buf[192];
        std::snprintf(
            buf, sizeof(buf),
            "BMxx80: Oversampling: Temp %dx Humid %dx Pressure %dx",
            1 << (osTemp_ - 1), 1 << (osHum_ - 1), 1 << (osPres_ - 1));
        printer_->log(buf);
        std::snprintf(buf, sizeof(buf), "BMxx80: IIR: %dx",
                      (1 << iirFilter_) - 1);
        printer_->log(buf);
    }
    iirFilter_ &= 0x07;
    reportTime_ = kBmeReportTime;
    chipRegisters_ = bme280Regs();
}

Task<int> Bme280Sensor::readId()
{
    auto resp = co_await i2cReadBytes({0xD0}, 1);
    co_return resp.empty() ? 0 : resp.at(0);
}

Task<int> Bme280Sensor::readBmp3Id()
{
    auto resp = co_await i2cReadBytes({0x00}, 1);
    co_return resp.empty() ? 0 : resp.at(0);
}

Task<std::vector<uint8_t>> Bme280Sensor::readRegister(
    const std::string& regName, int readLen)
{
    const int reg = chipRegisters_.at(regName);
    co_return co_await i2cReadBytes({static_cast<uint8_t>(reg)},
                                    readLen);
}

void Bme280Sensor::writeRegister(const std::string& regName,
                                 const std::vector<uint8_t>& data)
{
    const int reg = chipRegisters_.at(regName);
    std::vector<uint8_t> out;
    out.reserve(data.size() + 1);
    out.push_back(static_cast<uint8_t>(reg));
    out.insert(out.end(), data.begin(), data.end());
    i2cWriteBytes(out);
}

void Bme280Sensor::writeRegisterInt(const std::string& regName,
                                    int64_t value)
{
    writeRegister(regName, {static_cast<uint8_t>(value & 0xFF)});
}

Task<void> Bme280Sensor::initSensor()
{
    // Read chip id (BME_CHIP_ID_REG 0xD0, BMP3 0x00 fallback).
    int chipId = co_await readId();
    if (chipId == 0)
        chipId = co_await readBmp3Id();
    const auto chipIt = bmeChips().find(chipId);
    if (chipIt == bmeChips().end()) {
        if (printer_) {
            printer_->log(std::format(
                "bme280: Unknown Chip ID received {:#x}", chipId));
        }
    } else {
        chipType_ = chipIt->second;
        if (printer_) {
            // Upstream logs self.i2c.i2c_address, not the chip id.
            printer_->log(std::format(
                "bme280: Found Chip {} at {:#x}", chipType_,
                i2c_->getI2cAddress()));
        }
    }

    // Reset chip.
    writeRegisterInt("RESET", kBmeResetChipValue);
    co_await sleepUntil(*reactor_, reactor_->monotonic() + .5);

    // Make sure non-volatile memory has been copied to registers
    // (chip_registers_ is still BME280_REGS here, matching upstream).
    if (chipType_ != "BMP180") {
        int status = 0;
        {
            auto resp = co_await readRegister("STATUS", 1);
            status = resp.empty() ? 0 : resp.at(0);
        }
        while (status & kBmeStatusImUpdate) {
            co_await sleepUntil(*reactor_,
                                reactor_->monotonic() + .01);
            auto resp = co_await readRegister("STATUS", 1);
            status = resp.empty() ? 0 : resp.at(0);
        }
    }

    if (chipType_ == "BME680") {
        maxSampleTime_ =
            (1.25 + (2.3 * osTemp_) + ((2.3 * osPres_) + .575) +
             ((2.3 * osHum_) + .575)) /
            1000;
        chipRegisters_ = bme680Regs();
    } else if (chipType_ == "BMP180") {
        chipRegisters_ = bmp180Regs();
    } else if (chipType_ == "BMP388") {
        chipRegisters_ = bmp388Regs();
        writeRegister("PWR_CTRL",
                      {static_cast<uint8_t>(0x01 | 0x02 | 0x30)});
        writeRegister("OSR", {static_cast<uint8_t>(0 | 0)});
        writeRegister("ORD", {static_cast<uint8_t>(0x02)});
        writeRegister("INT_CTRL", {static_cast<uint8_t>(0b100000)});
    } else if (chipType_ == "BME280") {
        maxSampleTime_ =
            (1.25 + (2.3 * osTemp_) + ((2.3 * osPres_) + .575) +
             ((2.3 * osHum_) + .575)) /
            1000;
        chipRegisters_ = bme280Regs();
    } else {
        // BMP280 and unknown chips (upstream default path).
        maxSampleTime_ =
            (1.25 + (2.3 * osTemp_) + ((2.3 * osPres_) + .575)) / 1000;
        chipRegisters_ = bme280Regs();
    }

    // Read calibration data.
    std::vector<uint8_t> cal1, cal2;
    if (chipType_ == "BMP180") {
        cal1 = co_await readRegister("CAL_1", 22);
    } else if (chipType_ == "BMP388") {
        cal1 = co_await readRegister("CAL_1", 21);
    } else {
        cal1 = co_await readRegister("CAL_1", 26);
        cal2 = co_await readRegister("CAL_2", 16);
    }
    if (chipType_ == "BME280")
        dig_ = readCalBme280Hum(cal1, cal2);
    else if (chipType_ == "BMP280")
        dig_ = readCalBme280(cal1);
    else if (chipType_ == "BME680")
        dig_ = readCalBme680(cal1, cal2);
    else if (chipType_ == "BMP180")
        dig_ = readCalBmp180(cal1);
    else if (chipType_ == "BMP388")
        dig_ = readCalBmp388(cal1);

    if (chipType_ == "BME280" || chipType_ == "BMP280") {
        const double maxStandbyTime = kBmeReportTime - maxSampleTime_;
        // 0.5 ms
        int tSb = 0;
        if (chipType_ == "BME280") {
            if (maxStandbyTime > 1)
                tSb = 5;
            else if (maxStandbyTime > 0.5)
                tSb = 4;
            else if (maxStandbyTime > 0.25)
                tSb = 3;
            else if (maxStandbyTime > 0.125)
                tSb = 2;
            else if (maxStandbyTime > 0.0625)
                tSb = 1;
            else if (maxStandbyTime > 0.020)
                tSb = 7;
            else if (maxStandbyTime > 0.010)
                tSb = 6;
        } else {
            if (maxStandbyTime > 4)
                tSb = 7;
            else if (maxStandbyTime > 2)
                tSb = 6;
            else if (maxStandbyTime > 1)
                tSb = 5;
            else if (maxStandbyTime > 0.5)
                tSb = 4;
            else if (maxStandbyTime > 0.25)
                tSb = 3;
            else if (maxStandbyTime > 0.125)
                tSb = 2;
            else if (maxStandbyTime > 0.0625)
                tSb = 1;
        }
        const int cfg = (tSb << 5) | (iirFilter_ << 2);
        writeRegisterInt("CONFIG", cfg);
        if (chipType_ == "BME280")
            writeRegisterInt("CTRL_HUM", osHum_);
        // Enter normal (periodic) mode.
        const int meas = (osTemp_ << 5) | (osPres_ << 2) | kBmeModePeriodic;
        writeRegisterInt("CTRL_MEAS", meas);
    }

    if (chipType_ == "BME680") {
        writeRegisterInt("CONFIG", iirFilter_ << 2);
        // Should be set once and reused on every mode register write.
        writeRegisterInt("CTRL_HUM", osHum_ & 0x07);
        const int gasWait0 = calcGasHeaterDuration(gasHeatDuration_);
        writeRegisterInt("GAS_WAIT_0", gasWait0);
        const int resHeat0 = co_await calcGasHeaterResistance(gasHeatTemp_);
        writeRegisterInt("RES_HEAT_0", resHeat0);
        // Set initial heater current to reach Gas heater target on start.
        writeRegisterInt("IDAC_HEAT_0", 96);
    }
    co_return;
}

Task<double> Bme280Sensor::sampleOnce()
{
    if (chipType_ == "BME280" || chipType_ == "BMP280")
        co_return co_await sampleBme280();
    if (chipType_ == "BME680")
        co_return co_await sampleBme680();
    if (chipType_ == "BMP180")
        co_return co_await sampleBmp180();
    if (chipType_ == "BMP388")
        co_return co_await sampleBmp388();
    co_return Reactor::NEVER;
}

Task<double> Bme280Sensor::sampleBme280()
{
    // In normal mode data shadowing is performed so reading can be done
    // while measurements are in process.
    std::vector<uint8_t> data;
    try {
        if (chipType_ == "BME280")
            data = co_await readRegister("PRESSURE_MSB", 8);
        else
            data = co_await readRegister("PRESSURE_MSB", 6);
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("BME280: Error reading data");
        temp_ = pressure_ = humidity_ = .0;
        co_return Reactor::NEVER;
    }

    const int64_t tempRaw =
        (data.at(3) << 12) | (data.at(4) << 4) | (data.at(5) >> 4);
    temp_ = compensateTemp(tempRaw);
    const int64_t pressureRaw =
        (data.at(0) << 12) | (data.at(1) << 4) | (data.at(2) >> 4);
    pressure_ = compensatePressureBme280(pressureRaw) / 100.;
    if (chipType_ == "BME280") {
        const int64_t humidRaw = (data.at(6) << 8) | data.at(7);
        humidity_ = compensateHumidityBme280(humidRaw);
    }
    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "BME280 temperature %.1f outside range of "
                      "%.1f:%.1f",
                      temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + kBmeReportTime;
}

Task<double> Bme280Sensor::sampleBmp388()
{
    std::vector<uint8_t> status;
    try {
        status = co_await readRegister("STATUS", 1);
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("BME280: Error reading data");
        temp_ = pressure_ = humidity_ = .0;
        co_return Reactor::NEVER;
    }
    const int st = status.empty() ? 0 : status.at(0);
    if (st & 0b100000) {
        temp_ = co_await sampleBmp388Temp();
        if (temp_ < minTemp_ || temp_ > maxTemp_) {
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          "BME280 temperature %.1f outside range of "
                          "%.1f:%.1f",
                          temp_, minTemp_, maxTemp_);
            printer_->invokeShutdown(buf);
        }
    }
    if (st & 0b010000)
        pressure_ = co_await sampleBmp388Press() / 100.0;
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + kBmeReportTime;
}

Task<double> Bme280Sensor::sampleBmp388Temp()
{
    const auto xlsb = co_await readRegister("TEMP_XLSB", 1);
    const auto lsb = co_await readRegister("TEMP_LSB", 1);
    const auto msb = co_await readRegister("TEMP_MSB", 1);
    const int64_t adcT =
        (msb.at(0) << 16) + (lsb.at(0) << 8) + xlsb.at(0);
    double partial1 = adcT - dig_["T1"];
    double partial2 = dig_["T2"] * partial1;
    tFine_ = partial2 + partial1 * partial1 * dig_["T3"];
    if (tFine_ < -40.)
        tFine_ = -40.;
    if (tFine_ > 85.)
        tFine_ = 85.;
    co_return tFine_;
}

Task<double> Bme280Sensor::sampleBmp388Press()
{
    const auto xlsb = co_await readRegister("PRESS_XLSB", 1);
    const auto lsb = co_await readRegister("PRESS_LSB", 1);
    const auto msb = co_await readRegister("PRESS_MSB", 1);
    const int64_t adcP =
        (msb.at(0) << 16) + (lsb.at(0) << 8) + xlsb.at(0);
    double partial1 = dig_["P6"] * tFine_;
    double partial2 = dig_["P7"] * (tFine_ * tFine_);
    double partial3 = dig_["P8"] * tFine_ * tFine_ * tFine_;
    double partialOut1 = dig_["P5"] + partial1 + partial2 + partial3;
    partial1 = dig_["P2"] * tFine_;
    partial2 = dig_["P3"] * (tFine_ * tFine_);
    partial3 = dig_["P4"] * tFine_ * tFine_ * tFine_;
    const double partialOut2 =
        adcP * (dig_["P1"] + partial1 + partial2 + partial3);
    partial1 = static_cast<double>(adcP) * adcP;
    partial2 = dig_["P9"] + (dig_["P10"] * tFine_);
    partial3 = partial1 * partial2;
    const double partial4 = partial3 + adcP * adcP * adcP * dig_["P11"];
    double compPress = partialOut1 + partialOut2 + partial4;
    if (compPress < 30000)
        compPress = 30000;
    if (compPress > 125000)
        compPress = 125000;
    co_return compPress;
}

Task<double> Bme280Sensor::sampleBme680()
{
    bool runGas = false;
    // Check VOC once a while.
    if (reactor_->monotonic() - lastGasTime_ > 3) {
        const int gasConfig = kBmeRunGas | kBmeNbConv0;
        writeRegister("CTRL_GAS_1", {static_cast<uint8_t>(gasConfig)});
        runGas = true;
    }
    // Enter forced mode.
    const int meas = (osTemp_ << 5) | (osPres_ << 2) | kBmeMode;
    writeRegisterInt("CTRL_MEAS", meas);
    double maxSampleTime = maxSampleTime_;
    if (runGas)
        maxSampleTime += gasHeatDuration_ / 1000.;
    co_await sleepUntil(*reactor_, reactor_->monotonic() + maxSampleTime);
    std::vector<uint8_t> data, gasData = {0, 0};
    try {
        // wait until results are ready
        int status = 0;
        {
            auto resp = co_await readRegister("EAS_STATUS_0", 1);
            status = resp.empty() ? 0 : resp.at(0);
        }
        while (status & kBmeMeasureInProgress) {
            co_await sleepUntil(*reactor_,
                                reactor_->monotonic() + maxSampleTime_);
            auto resp = co_await readRegister("EAS_STATUS_0", 1);
            status = resp.empty() ? 0 : resp.at(0);
        }
        // Nothing in progress and no new data.
        if (!(status & kBmeEasNewData))
            co_return reactor_->monotonic() + kBmeReportTime;
        data = co_await readRegister("PRESSURE_MSB", 8);
        if (runGas)
            gasData = co_await readRegister("GAS_R_MSB", 2);
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("BME680: Error reading data");
        temp_ = pressure_ = humidity_ = gas_ = .0;
        co_return Reactor::NEVER;
    }

    const int64_t tempRaw =
        (data.at(3) << 12) | (data.at(4) << 4) | (data.at(5) >> 4);
    if (tempRaw != 0x80000)
        temp_ = compensateTemp(tempRaw);
    const int64_t pressureRaw =
        (data.at(0) << 12) | (data.at(1) << 4) | (data.at(2) >> 4);
    if (pressureRaw != 0x80000)
        pressure_ = compensatePressureBme680(pressureRaw) / 100.;
    const int64_t humidRaw = (data.at(6) << 8) | data.at(7);
    humidity_ = compensateHumidityBme680(humidRaw);

    const bool gasValid = ((gasData.at(1) & 0x20) == 0x20);
    if (gasValid) {
        const bool gasHeaterStable = ((gasData.at(1) & 0x10) == 0x10);
        if (!gasHeaterStable && printer_)
            printer_->log("BME680: Gas heater didn't reach target");
        const int64_t gasRaw =
            (gasData.at(0) << 2) | ((gasData.at(1) & 0xC0) >> 6);
        const int gasRange = gasData.at(1) & 0x0F;
        gas_ = co_await compensateGas(gasRaw, gasRange);
        // Disable gas measurement on success.
        writeRegister("CTRL_GAS_1", {static_cast<uint8_t>(kBmeNbConv0)});
        lastGasTime_ = reactor_->monotonic();
    }

    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "BME680 temperature %.1f outside range of "
                      "%.1f:%.1f",
                      temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + kBmeReportTime;
}

Task<double> Bme280Sensor::sampleBmp180()
{
    // Temperature conversion.
    writeRegisterInt("CTRL_MEAS",
                     chipRegisters_.at("CRV_TEMP"));
    std::vector<uint8_t> data;
    try {
        co_await sleepUntil(*reactor_, reactor_->monotonic() + .01);
        data = co_await readRegister("REG_MSB", 2);
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("BMP180: Error reading temperature");
        temp_ = pressure_ = .0;
        co_return Reactor::NEVER;
    }
    const int64_t tempRaw = (data.at(0) << 8) | data.at(1);

    // Pressure conversion.
    writeRegisterInt("CTRL_MEAS",
                     chipRegisters_.at("CRV_PRES") |
                         (osPres_ << 6));
    int64_t pressureRaw;
    try {
        co_await sleepUntil(*reactor_, reactor_->monotonic() + .01);
        data = co_await readRegister("REG_MSB", 3);
        pressureRaw =
            ((data.at(0) << 16) | (data.at(1) << 8) | data.at(2)) >>
            (8 - osPres_);
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("BMP180: Error reading pressure");
        temp_ = pressure_ = .0;
        co_return Reactor::NEVER;
    }

    temp_ = compensateTempBmp180(tempRaw);
    pressure_ = compensatePressureBmp180(pressureRaw) / 100.;
    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "BMP180 temperature %.1f outside range of "
                      "%.1f:%.1f",
                      temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + kBmeReportTime;
}

double Bme280Sensor::compensateTemp(int64_t rawTemp)
{
    const double var1 =
        (rawTemp / 16384. - (dig_["T1"] / 1024.)) * dig_["T2"];
    const double var2 =
        ((rawTemp / 131072.) - (dig_["T1"] / 8192.)) *
        ((rawTemp / 131072.) - (dig_["T1"] / 8192.)) * dig_["T3"];
    tFine_ = var1 + var2;
    return tFine_ / 5120.0;
}

double Bme280Sensor::compensatePressureBme280(int64_t rawPressure)
{
    const double tFine = tFine_;
    double var1 = tFine / 2. - 64000.;
    double var2 = var1 * var1 * dig_["P6"] / 32768.;
    var2 = var2 + var1 * dig_["P5"] * 2.;
    var2 = var2 / 4. + (dig_["P4"] * 65536.);
    var1 = (dig_["P3"] * var1 * var1 / 524288. + dig_["P2"] * var1) /
           524288.;
    var1 = (1. + var1 / 32768.) * dig_["P1"];
    if (var1 == 0.)
        return 0.;
    double pressure = 1048576.0 - rawPressure;
    pressure = ((pressure - var2 / 4096.) * 6250.) / var1;
    var1 = dig_["P9"] * pressure * pressure / 2147483648.;
    var2 = pressure * dig_["P8"] / 32768.;
    return pressure + (var1 + var2 + dig_["P7"]) / 16.;
}

double Bme280Sensor::compensatePressureBme680(int64_t rawPressure)
{
    const double tFine = tFine_;
    double var1 = tFine / 2. - 64000.;
    double var2 = var1 * var1 * dig_["P6"] / 131072.;
    var2 = var2 + var1 * dig_["P5"] * 2.;
    var2 = var2 / 4. + (dig_["P4"] * 65536.);
    var1 = (dig_["P3"] * var1 * var1 / 16384. + dig_["P2"] * var1) /
           524288.;
    var1 = (1. + var1 / 32768.) * dig_["P1"];
    if (var1 == 0.)
        return 0.;
    double pressure = 1048576.0 - rawPressure;
    pressure = ((pressure - var2 / 4096.) * 6250.) / var1;
    var1 = dig_["P9"] * pressure * pressure / 2147483648.;
    var2 = pressure * dig_["P8"] / 32768.;
    const double var3 = (pressure / 256.) * (pressure / 256.) *
                        (pressure / 256.) * (dig_["P10"] / 131072.);
    return pressure + (var1 + var2 + var3 + (dig_["P7"] * 128.)) / 16.;
}

double Bme280Sensor::compensateHumidityBme280(int64_t rawHumidity)
{
    const double tFine = tFine_;
    double humidity = tFine - 76800.;
    const double h1 = rawHumidity -
                      (dig_["H4"] * 64. + dig_["H5"] / 16384. * humidity);
    const double h2 =
        (dig_["H2"] / 65536. *
         (1. + dig_["H6"] / 67108864. * humidity *
                  (1. + dig_["H3"] / 67108864. * humidity)));
    humidity = h1 * h2;
    humidity = humidity * (1. - dig_["H1"] * humidity / 524288.);
    return std::min(100., std::max(0., humidity));
}

double Bme280Sensor::compensateHumidityBme680(int64_t rawHumidity)
{
    const double tempComp = temp_;
    const double var1 = rawHumidity -
                        (dig_["H1"] * 16. + (dig_["H3"] / 2.) * tempComp);
    const double var2 =
        var1 * ((dig_["H2"] / 262144.) *
                (1. + ((dig_["H4"] / 16384.) * tempComp) +
                 ((dig_["H5"] / 1048576.) * tempComp * tempComp)));
    const double var3 = dig_["H6"] / 16384.;
    const double var4 = dig_["H7"] / 2097152.;
    double humidity = var2 + ((var3 + (var4 * tempComp)) * var2 * var2);
    return std::min(100., std::max(0., humidity));
}

Task<double> Bme280Sensor::compensateGas(int64_t gasRaw, int gasRange)
{
    // Upstream read_register('RANGE_SWITCHING_ERROR', 1)[0].
    auto resp = co_await readRegister("RANGE_SWITCHING_ERROR", 1);
    const int gasSwitchingError = resp.empty() ? 0 : resp.at(0);
    const auto& constants = bme680GasConstants();
    const auto it = constants.find(gasRange & 0x0F);
    if (it == constants.end())
        co_return 0.;
    const double var1 =
        (1340. + 5. * gasSwitchingError) * it->second.first;
    co_return var1 * it->second.second / (gasRaw - 512. + var1);
}

Task<int> Bme280Sensor::calcGasHeaterResistance(int targetTemp)
{
    const double ambTemp = temp_;
    // Upstream read_register('RES_HEAT_VAL', 3).
    auto heaterData = co_await readRegister("RES_HEAT_VAL", 3);
    const int resHeatVal = getSignedByte(heaterData, 0);
    const int resHeatRange = (heaterData.at(2) & 0x30) >> 4;
    const double var1 = (dig_["G1"] / 16.) + 49.;
    const double var2 = ((dig_["G2"] / 32768.) * 0.0005) + 0.00235;
    const double var3 = dig_["G3"] / 1024.;
    const double var4 = var1 * (1. + (var2 * targetTemp));
    const double var5 = var4 + (var3 * ambTemp);
    const double resHeat =
        3.4 * ((var5 * (4. / (4. + resHeatRange)) *
                (1. / (1. + (resHeatVal * 0.002)))) -
               25.);
    co_return static_cast<int>(resHeat);
}

int Bme280Sensor::calcGasHeaterDuration(int durationMs)
{
    if (durationMs >= 4032)
        return 0xff;
    int factor = 0;
    while (durationMs > 0x3F) {
        durationMs /= 4;
        factor += 1;
    }
    return durationMs + (factor * 64);
}

double Bme280Sensor::compensateTempBmp180(int64_t rawTemp)
{
    const double x1 = (rawTemp - dig_["AC6"]) * dig_["AC5"] / 32768.;
    const double x2 = dig_["MC"] * 2048 / (x1 + dig_["MD"]);
    const double b5 = x1 + x2;
    tFine_ = b5;
    return (b5 + 8) / 16. / 10.;
}

double Bme280Sensor::compensatePressureBmp180(int64_t rawPressure)
{
    const double b5 = tFine_;
    const double b6 = b5 - 4000;
    double x1 = (dig_["B2"] * (b6 * b6 / 4096)) / 2048;
    double x2 = dig_["AC2"] * b6 / 2048;
    double x3 = x1 + x2;
    double b3 = (static_cast<int64_t>(dig_["AC1"] * 4 + x3) << osPres_) +
                2;
    b3 /= 4;
    x1 = dig_["AC3"] * b6 / 8192;
    x2 = (dig_["B1"] * (b6 * b6 / 4096)) / 65536;
    x3 = ((x1 + x2) + 2) / 4;
    const double b4 = dig_["AC4"] * (x3 + 32768) / 32768;
    const double b7 = (rawPressure - b3) * (50000 >> osPres_);
    double p;
    if (b7 < 0x80000000)
        p = (b7 * 2) / b4;
    else
        p = (b7 / b4) * 2;
    x1 = (p / 256) * (p / 256);
    x1 = (x1 * 3038) / 65536;
    x2 = (-7357 * p) / 65536;
    p = p + (x1 + x2 + 3791) / 16.;
    return p;
}

void Bme280Sensor::fillExtraStatus(StatusMap& res)
{
    res.items["pressure"] = statusDouble(pressure_);
    if (chipType_ == "BME280" || chipType_ == "BME680")
        res.items["humidity"] = statusDouble(humidity_);
    if (chipType_ == "BME680")
        res.items["gas"] = statusDouble(gas_);
}

// NOTE on compensateGas/calcGasHeaterResistance: upstream performs two
// additional synchronous i2c reads inside these helpers
// (RANGE_SWITCHING_ERROR and RES_HEAT_VAL).  Because our i2c reads are
// coroutines, the BME680 paths inline equivalent reads — see
// sampleBme680GasRead/calcGasHeaterResistanceAsync below.

// ---------------------------------------------------------------------------
// htu21d.py
// ---------------------------------------------------------------------------

namespace htu21d {
const std::map<std::string, int>& commands()
{
    static const std::map<std::string, int> m = {
        {"HTU21D_TEMP", 0xE3},   {"HTU21D_HUMID", 0xE5},
        {"HTU21D_TEMP_NH", 0xF3}, {"HTU21D_HUMID_NH", 0xF5},
        {"WRITE", 0xE6},        {"READ", 0xE7},
        {"RESET", 0xFE}};
    return m;
}
const std::map<std::string, int>& resolutions()
{
    static const std::map<std::string, int> m = {
        {"TEMP14_HUM12", 0x00}, {"TEMP13_HUM10", 0x80},
        {"TEMP12_HUM08", 0x01}, {"TEMP11_HUM11", 0x81}};
    return m;
}
const std::map<
    std::string,
    std::map<std::string, std::pair<double, double>>>& devices()
{
    static const std::map<
        std::string,
        std::map<std::string, std::pair<double, double>>> m = {
        {"SI7013",
         {{"TEMP14_HUM12", {.11, .12}}, {"TEMP13_HUM10", {.7, .5}},
          {"TEMP12_HUM08", {.4, .4}},  {"TEMP11_HUM11", {.3, .7}}}},
        {"SI7020",
         {{"TEMP14_HUM12", {.11, .12}}, {"TEMP13_HUM10", {.7, .5}},
          {"TEMP12_HUM08", {.4, .4}},  {"TEMP11_HUM11", {.3, .7}}}},
        {"SI7021",
         {{"TEMP14_HUM12", {.11, .12}}, {"TEMP13_HUM10", {.7, .5}},
          {"TEMP12_HUM08", {.4, .4}},  {"TEMP11_HUM11", {.3, .7}}}},
        {"SHT21",
         {{"TEMP14_HUM12", {.85, .29}}, {"TEMP13_HUM10", {.43, .9}},
          {"TEMP12_HUM08", {.22, .4}},  {"TEMP11_HUM11", {.11, .15}}}},
        {"HTU21D",
         {{"TEMP14_HUM12", {.50, .16}}, {"TEMP13_HUM10", {.25, .5}},
          {"TEMP12_HUM08", {.13, .3}},  {"TEMP11_HUM11", {.12, .8}}}}};
    return m;
}
std::string deviceNameForId(int id)
{
    // Upstream ID_MAP.
    switch (id) {
    case 0x0D: return "SI7013";
    case 0x14: return "SI7020";
    case 0x15: return "SI7021";
    case 0x31:
    case 0x01: return "SHT21";
    case 0x32: return "HTU21D";
    default: return "Unknown";
    }
}
uint32_t checkCrc8(uint32_t data)
{
    for (int bit = 0; bit < 16; ++bit) {
        if (data & 0x8000)
            data = (data << 1) ^ 0x13100;
        else
            data <<= 1;
    }
    return data >> 8;
}
} // namespace htu21d

Htu21dSensor::Htu21dSensor(ConfigWrapper& config)
    : EnvSensorBase(config, "htu21d")
{
    i2c_ = mcuI2cFromConfig(config, htu21d::kI2cAddr, 100000);
    mcu_ = &i2c_->getMcu();
    holdMaster_ =
        config.getBoolOr("htu21d_hold_master", false).value_or(false);
    resolution_ = config
                      .getOr("htu21d_resolution",
                             std::string("TEMP12_HUM08"))
                      .value_or("TEMP12_HUM08");
    if (!htu21d::resolutions().count(resolution_)) {
        // Upstream error lists dict keys in insertion order.
        static const char* kOrder[] = {"TEMP14_HUM12", "TEMP13_HUM10",
                                       "TEMP12_HUM08", "TEMP11_HUM11"};
        std::string valid;
        for (size_t i = 0; i < 4; ++i) {
            if (i)
                valid += "|";
            valid += kOrder[i];
        }
        throw ConfigError("Invalid HTU21D Resolution. Valid are " + valid);
    }
    deviceId_ = config.get("sensor_type");
    reportTime_ = static_cast<double>(
        config.getIntOr("htu21d_report_time", 30, 5).value_or(30));
}

Task<void> Htu21dSensor::initSensor()
{
    // Device Soft Reset.
    i2cWriteBytes({static_cast<uint8_t>(htu21d::commands().at("RESET"))});
    // Wait 15ms after reset.
    co_await sleepUntil(*reactor_, reactor_->monotonic() + .15);

    // Read ChipId (SERIAL[2], SERIAL[3] = 0xFC, 0xC9).
    auto resp = co_await i2cReadBytes({0xFC, 0xC9}, 3);
    const int rdevIdRaw =
        (resp.at(0) << 8) | resp.at(1);
    const int checksum = resp.at(2);
    if (htu21d::checkCrc8(rdevIdRaw) != static_cast<uint32_t>(checksum)) {
        if (printer_)
            printer_->log("htu21d: Reading deviceId !Checksum error!");
    }
    const int rdevId = rdevIdRaw >> 8;
    const std::string guessDev = htu21d::deviceNameForId(rdevId);
    if (guessDev == deviceId_) {
        if (printer_) {
            printer_->log(std::format("htu21d: Found Device Type {}",
                                      guessDev));
        }
    } else {
        if (printer_) {
            printer_->log(std::format(
                "htu21d: Unknown Device ID {:#x} ", rdevId));
        }
    }
    if (deviceId_ != guessDev && printer_) {
        printer_->log(std::format(
            "htu21d: Found device {}. Forcing to type {} as config.",
            guessDev, deviceId_));
    }

    // Set Resolution.
    resp = co_await i2cReadBytes(
        {static_cast<uint8_t>(htu21d::commands().at("READ"))}, 1);
    int registerData = resp.at(0) & 0x7E;
    registerData |= htu21d::resolutions().at(resolution_);
    // Upstream quirk: i2c_write([WRITE], registerData) — the second
    // positional arg is minclock, so the register value is never sent
    // as data (upstream bug, replicated faithfully).
    i2c_->i2cWrite({static_cast<uint8_t>(
                        htu21d::commands().at("WRITE"))},
                   registerData);
    if (printer_) {
        printer_->log(std::format("htu21d: Setting resolution to {} ",
                                  resolution_));
    }
    co_return;
}

Task<double> Htu21dSensor::sampleOnce()
{
    try {
        const auto& dev =
            htu21d::devices().at(deviceId_).at(resolution_);
        // Read Temperature.
        i2cWriteBytes({static_cast<uint8_t>(
            htu21d::commands().at(holdMaster_ ? "HTU21D_TEMP"
                                              : "HTU21D_TEMP_NH"))});
        co_await sleepUntil(*reactor_, reactor_->monotonic() + dev.first);
        auto resp = co_await i2cReadBytes({}, 3);
        const int rtemp = (resp.at(0) << 8) | resp.at(1);
        if (htu21d::checkCrc8(rtemp) !=
            static_cast<uint32_t>(resp.at(2))) {
            if (printer_)
                printer_->log(
                    "htu21d: Checksum error on Temperature reading!");
        } else {
            temp_ = (0.002681 * rtemp) - 46.85;
        }

        // Read Humidity.
        i2cWriteBytes({static_cast<uint8_t>(
            htu21d::commands().at(holdMaster_ ? "HTU21D_HUMID"
                                              : "HTU21D_HUMID_NH"))});
        co_await sleepUntil(*reactor_, reactor_->monotonic() + dev.second);
        resp = co_await i2cReadBytes({}, 3);
        int rhumid = (resp.at(0) << 8) | resp.at(1);
        if (htu21d::checkCrc8(rhumid) !=
            static_cast<uint32_t>(resp.at(2))) {
            if (printer_)
                printer_->log(
                    "htu21d: Checksum error on Humidity reading!");
        } else {
            // clear status bits — humidity always returns xxxxxx10
            rhumid ^= 0x02;
            humidity_ = (0.001907 * rhumid) - 6;
            if (humidity_ < 0)
                humidity_ = 0;
            else if (humidity_ > 100)
                humidity_ = 100;
            // Only for HTU21D & SHT21: temperature compensated humidity.
            if ((deviceId_ == "SHT21" || deviceId_ == "HTU21D") &&
                temp_ > 0 && temp_ < 80)
                humidity_ += (25.0 - temp_) * (-0.15);
        }
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("htu21d: Error reading data");
        temp_ = humidity_ = .0;
        co_return Reactor::NEVER;
    }

    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "HTU21D temperature %.1f outside range of "
                      "%.1f:%.01f",
                      temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + reportTime_;
}

void Htu21dSensor::fillExtraStatus(StatusMap& res)
{
    res.items["humidity"] = statusDouble(humidity_);
}

// ---------------------------------------------------------------------------
// sht3x.py
// ---------------------------------------------------------------------------

namespace {
// Upstream SHT3X_CMD.
const std::vector<uint8_t>& sht3xMeasureStretch()
{
    // PERIODIC 2HZ HIGH_REP — enabled once at init; FETCH used per sample.
    static const std::vector<uint8_t> v = {0x22, 0x36};
    return v;
}
const std::vector<uint8_t>& sht3xBreak()
{
    static const std::vector<uint8_t> v = {0x30, 0x93};
    return v;
}
const std::vector<uint8_t>& sht3xSoftReset()
{
    static const std::vector<uint8_t> v = {0x30, 0xA2};
    return v;
}
const std::vector<uint8_t>& sht3xStatusRead()
{
    static const std::vector<uint8_t> v = {0xF3, 0x2D};
    return v;
}
const std::vector<uint8_t>& sht3xFetch()
{
    static const std::vector<uint8_t> v = {0xE0, 0x00};
    return v;
}
} // namespace

Sht3xSensor::Sht3xSensor(ConfigWrapper& config)
    : EnvSensorBase(config, "sht3x")
{
    i2c_ = mcuI2cFromConfig(config, 0x44, 100000);
    mcu_ = &i2c_->getMcu();
    reportTime_ = static_cast<double>(
        config.getIntOr("sht3x_report_time", 1, 1).value_or(1));
    // Upstream config.get('sensor_type') — required.
    deviceId_ = config.get("sensor_type");
}

uint8_t Sht3xSensor::crc8(uint16_t data)
{
    // crc8 polynomial for 16bit value, CRC8 -> x^8 + x^5 + x^4 + 1
    constexpr uint8_t kPoly = 0x31;
    uint8_t crc = 0xFF;
    const uint8_t bytes[2] = {static_cast<uint8_t>(data >> 8),
                              static_cast<uint8_t>(data & 0xFF)};
    for (uint8_t byte : bytes) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i) {
            if (crc & 0x80)
                crc = (crc << 1) ^ kPoly;
            else
                crc <<= 1;
        }
    }
    return crc & 0xFF;
}

Task<void> Sht3xSensor::initSensor()
{
    // Device Soft Reset sequence (break + soft reset).
    i2cWriteBytes(sht3xBreak());
    // Break takes ~ 1ms.
    co_await sleepUntil(*reactor_, reactor_->monotonic() + .0015);
    i2cWriteBytes(sht3xSoftReset());
    // Wait <=1.5ms after reset.
    co_await sleepUntil(*reactor_, reactor_->monotonic() + .0015);

    auto status = co_await i2cReadBytes(sht3xStatusRead(), 3);
    const uint16_t statusVal =
        (status.at(0) << 8) | status.at(1);
    if (crc8(statusVal) != status.at(2)) {
        if (printer_)
            printer_->log("sht3x: Reading status - checksum error!");
    }

    // Enable periodic mode.
    i2cWriteBytes(sht3xMeasureStretch());
    // Wait <=15.5ms for first measurement.
    co_await sleepUntil(*reactor_, reactor_->monotonic() + .0155);
    co_return;
}

Task<double> Sht3xSensor::sampleOnce()
{
    try {
        // Read measurement (upstream retries 5x on command_error with
        // retry=False and a 0.5s pause between attempts).
        std::vector<uint8_t> response;
        int retries = 5;
        std::exception_ptr lastError;
        while (retries > 0 && response.empty()) {
            bool ok = false;
            try {
                response = co_await i2cReadBytes(sht3xFetch(), 6,
                                                 /*retry=*/false);
                ok = true;
            } catch (const McuError&) {
                // Upstream retries on printer.command_error only.
                lastError = std::current_exception();
                --retries;
            } catch (const CommandError&) {
                lastError = std::current_exception();
                --retries;
            }
            // co_await is not permitted inside a catch handler.
            if (!ok)
                co_await sleepUntil(*reactor_,
                                    reactor_->monotonic() + .5);
        }
        if (response.empty()) {
            if (lastError)
                std::rethrow_exception(lastError);
            throw McuError("sht3x: no response");
        }
        const uint16_t rtemp = (response.at(0) << 8) | response.at(1);
        if (crc8(rtemp) != response.at(2)) {
            if (printer_)
                printer_->log(
                    "sht3x: Checksum error on Temperature reading!");
        } else {
            temp_ = -45 + (175 * rtemp / 65535.);
        }
        const uint16_t rhumid = (response.at(3) << 8) | response.at(4);
        if (crc8(rhumid) != response.at(5)) {
            if (printer_)
                printer_->log(
                    "sht3x: Checksum error on Humidity reading!");
        } else {
            humidity_ = 100 * rhumid / 65535.;
        }
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("sht3x: Error reading data");
        temp_ = humidity_ = .0;
        co_return Reactor::NEVER;
    }

    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "sht3x: temperature %.1f outside range of "
                      "%.1f:%.01f",
                      temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + reportTime_;
}

void Sht3xSensor::fillExtraStatus(StatusMap& res)
{
    res.items["humidity"] = statusDouble(std::round(humidity_ * 10.) / 10.);
}

// ---------------------------------------------------------------------------
// lm75.py
// ---------------------------------------------------------------------------

const std::map<std::string, int>& Lm75Sensor::registers()
{
    static const std::map<std::string, int> m = {
        {"TEMP", 0x00}, {"CONF", 0x01}, {"THYST", 0x02},
        {"TOS", 0x03}, {"PRODID", 0x07}};
    return m;
}

Lm75Sensor::Lm75Sensor(ConfigWrapper& config)
    : EnvSensorBase(config, "lm75")
{
    i2c_ = mcuI2cFromConfig(config, 0x48, 100000);
    mcu_ = &i2c_->getMcu();
    reportTime_ = config
                      .getFloatOr("lm75_report_time", 0.8, 0.5)
                      .value_or(0.8);
}

Task<std::vector<uint8_t>> Lm75Sensor::readRegister(
    const std::string& regName, int readLen)
{
    const int reg = registers().at(regName);
    co_return co_await i2cReadBytes({static_cast<uint8_t>(reg)}, readLen);
}

void Lm75Sensor::writeRegister(const std::string& regName, int64_t data)
{
    const int reg = registers().at(regName);
    i2cWriteBytes({static_cast<uint8_t>(reg),
                   static_cast<uint8_t>(data & 0xFF)});
}

Task<void> Lm75Sensor::initSensor()
{
    // Check and report the chip ID but ignore errors since many chips
    // don't have it.
    try {
        auto prodid = co_await readRegister("PRODID", 1);
        if (printer_) {
            printer_->log(std::format("lm75: Chip ID {:#x}",
                                      prodid.empty() ? 0
                                                     : prodid.at(0)));
        }
    } catch (...) {
    }
    co_return;
}

Task<double> Lm75Sensor::sampleOnce()
{
    try {
        auto sample = co_await readRegister("TEMP", 2);
        // The temp sample is encoded in the top 9 bits of a 16-bit
        // value. Resolution is 0.5 degrees C.
        temp_ = sample.at(0) + (sample.at(1) >> 7) * 0.5;
    } catch (const std::exception&) {
        if (printer_)
            printer_->log("lm75: Error reading data");
        temp_ = 0.0;
        co_return Reactor::NEVER;
    }
    if (temp_ < minTemp_ || temp_ > maxTemp_) {
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "LM75 temperature %.1f outside range of "
                      "%.1f:%.01f",
                      temp_, minTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    const double measuredTime = reactor_->monotonic();
    reportCallback(measuredTime);
    co_return measuredTime + reportTime_;
}

// ---------------------------------------------------------------------------
// ds18b20.py
// ---------------------------------------------------------------------------

Ds18b20Sensor::Ds18b20Sensor(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , name_(lastWord(config.getName()))
    , objectName_("ds18b20 " + name_)
{
    // Upstream bytearray(config.get("serial_no").encode()) — the ASCII
    // bytes of the configured serial string.
    const std::string serialNo = config.get("serial_no");
    sensorId_.assign(serialNo.begin(), serialNo.end());
    reportTime_ = config
                      .getFloatOr("ds18_report_time",
                                  ds18b20::kReportTime,
                                  ds18b20::kMinReportTime)
                      .value_or(ds18b20::kReportTime);
    const std::string mcuName = config.get("sensor_mcu");
    mcu_ = lookupPrinterMcu(printer_, mcuName);
    if (!mcu_)
        throw ConfigError("ds18b20: sensor_mcu '" + mcuName +
                          "' did not produce an mcu object");
    oid_ = mcu_->createOid();
    responseHandle_ = mcu_->registerSerialResponse(
        [this](const ResponseParams& params) { handleResponse(params); },
        "ds18b20_result oid=%c next_clock=%u value=%i fault=%u",
        static_cast<uint8_t>(oid_));
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void Ds18b20Sensor::setupMinMax(double minTemp, double maxTemp)
{
    minTemp_ = minTemp;
    maxTemp_ = maxTemp;
}

void Ds18b20Sensor::registerObject(
    const std::shared_ptr<PrinterObject>& self)
{
    printer_->addObject(objectName_, self);
}

void Ds18b20Sensor::fault(const std::string& msg)
{
    printer_->invokeAsyncShutdown(msg);
}

void Ds18b20Sensor::buildConfig()
{
    // sid = "".join("%02x" % x for x in sensor_id) — hex of ASCII bytes.
    std::string sid;
    char buf[3];
    for (uint8_t b : sensorId_) {
        std::snprintf(buf, sizeof(buf), "%02x", b);
        sid += buf;
    }
    mcu_->addConfigCmd(std::format(
        "config_ds18b20 oid={} serial={} max_error_count={}", oid_, sid,
        ds18b20::kMaxConsecutiveErrors));

    const int64_t clock = mcu_->getQuerySlot(oid_);
    reportClock_ = mcu_->secondsToClock(reportTime_);
    mcu_->addConfigCmd(
        std::format(
            "query_ds18b20 oid={} clock={} rest_ticks={}"
            " min_value={} max_value={}",
            oid_, clock, reportClock_,
            static_cast<int64_t>(minTemp_ * 1000),
            static_cast<int64_t>(maxTemp_ * 1000)),
        true);
}

void Ds18b20Sensor::handleResponse(const ResponseParams& params)
{
    const double temp = paramInt(params, "value") / 1000.0;
    const int64_t fault = paramInt(params, "fault");
    if (fault) {
        if (printer_) {
            char buf[160];
            std::snprintf(buf, sizeof(buf),
                          "ds18b20 reports fault %ld (temp=%.1f)",
                          static_cast<long>(fault), temp);
            printer_->log(buf);
        }
        return;
    }
    const int64_t nextClock = mcu_->clock32ToClock64(
        static_cast<uint32_t>(paramInt(params, "next_clock")));
    const int64_t lastReadClock = nextClock - reportClock_;
    const double lastReadTime = mcu_->clockToPrintTime(lastReadClock);
    // NOTE: upstream never stores temp on the sensor object —
    // get_status('temperature') stays 0.0.  Faithful port.
    if (callback_)
        callback_(lastReadTime, temp);
}

StatusMap Ds18b20Sensor::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["temperature"] =
        statusDouble(std::round(temp_ * 100.) / 100.);
    return res;
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerEnvSensorModules(ModuleRegistry& registry)
{
    // bme280.load_config — module registers only the BME280 sensor
    // factory on 'heaters' (upstream has no [bme280] section object;
    // BME280 self-registers "bme280 <name>" when a heater instantiates
    // it).
    registry.registerModule(
        "bme280", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            pheaters->addSensorFactory(
                "BME280",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = std::make_shared<Bme280Sensor>(c);
                    obj->registerObject(obj);
                    return obj;
                });
            return nullptr;
        });

    // ds18b20.load_config — [ds18b20] module registers only the
    // DS18B20 sensor factory on 'heaters' (no [ds18b20] section object;
    // upstream DS18B20 never calls printer.add_object).
    registry.registerModule(
        "ds18b20", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            pheaters->addSensorFactory(
                "DS18B20",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    return std::make_shared<Ds18b20Sensor>(c);
                });
            return nullptr;
        });

    // htu21d.load_config — registers SI7013/Si7020/Si7021/SHT21/HTU21D.
    registry.registerModule(
        "htu21d", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            for (const auto& stype : htu21d::devices()) {
                pheaters->addSensorFactory(
                    stype.first,
                    [](ConfigWrapper& c)
                        -> std::shared_ptr<TemperatureSensor> {
                        auto obj =
                            std::make_shared<Htu21dSensor>(c);
                        obj->registerObject(obj);
                        return obj;
                    });
            }
            return nullptr;
        });

    // sht3x.load_config — [sht3x] singleton.
    registry.registerModule(
        "sht3x", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            pheaters->addSensorFactory(
                "SHT3X",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = std::make_shared<Sht3xSensor>(c);
                    obj->registerObject(obj);
                    return obj;
                });
            return nullptr;
        });

    // aht10.load_config — [aht10] singleton (AHT10/AHT1X/AHT2X/AHT3X).
    registry.registerModule(
        "aht10", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            // Backwards compatibility alias.
            pheaters->addSensorFactory(
                "AHT10",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = aht1xCreate(c);
                    obj->registerObject(obj);
                    return obj;
                });
            pheaters->addSensorFactory(
                "AHT1X",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = aht1xCreate(c);
                    obj->registerObject(obj);
                    return obj;
                });
            pheaters->addSensorFactory(
                "AHT2X",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = aht2xCreate(c);
                    obj->registerObject(obj);
                    return obj;
                });
            pheaters->addSensorFactory(
                "AHT3X",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = aht3xCreate(c);
                    obj->registerObject(obj);
                    return obj;
                });
            return nullptr;
        });

    // lm75.load_config — [lm75] singleton.
    registry.registerModule(
        "lm75", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            pheaters->addSensorFactory(
                "LM75",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = std::make_shared<Lm75Sensor>(c);
                    obj->registerObject(obj);
                    return obj;
                });
            return nullptr;
        });
}

} // namespace tether::klipper::host
