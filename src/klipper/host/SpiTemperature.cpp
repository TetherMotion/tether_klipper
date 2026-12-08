// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file SpiTemperature.cpp
 * @brief KLIPPY-040 — host port of klippy/extras/spi_temperature.py
 *        (pinned Klipper commit ce7002b).
 */

#include "tether/klipper/host/SpiTemperature.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {

namespace {

/// Extract an integer field from ResponseParams (StatusMap).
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

} // namespace

// ---------------------------------------------------------------------------
// SensorBase (upstream spi_temperature.SensorBase)
// ---------------------------------------------------------------------------

SpiSensorBase::SpiSensorBase(ConfigWrapper& config,
                             const char* chipType,
                             std::vector<uint8_t> configCmd,
                             int spiMode)
    : chipType_(chipType)
{
    // self.spi = bus.MCU_SPI_from_config(config, spi_mode,
    //     pin_option="sensor_pin", default_speed=4000000)
    spi_ = mcuSpiFromConfig(config, spiMode, "sensor_pin", 4000000);
    if (!configCmd.empty())
        spi_->spiSend(configCmd);
    mcu_ = &spi_->getMcu();
    // Reader chip configuration
    oid_ = mcu_->createOid();
    responseHandle_ = mcu_->registerSerialResponse(
        [this](const ResponseParams& params) {
            handleSpiResponse(params);
        },
        "thermocouple_result oid=%c next_clock=%u value=%u fault=%c",
        static_cast<uint8_t>(oid_));
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void SpiSensorBase::setupMinMax(double minTemp, double maxTemp)
{
    const double adcRange[2] = {static_cast<double>(calcAdc(minTemp)),
                                static_cast<double>(calcAdc(maxTemp))};
    minSampleValue_ = std::min(adcRange[0], adcRange[1]);
    maxSampleValue_ = std::max(adcRange[0], adcRange[1]);
}

void SpiSensorBase::buildConfig()
{
    // config_thermocouple oid=%u spi_oid=%u thermocouple_type=%s
    mcu_->addConfigCmd(std::format(
        "config_thermocouple oid={} spi_oid={} thermocouple_type={}",
        oid_, spi_->getOid(), chipType_));
    const int64_t clock = mcu_->getQuerySlot(oid_);
    reportClock_ = mcu_->secondsToClock(kReportTime);
    mcu_->addConfigCmd(std::format(
        "query_thermocouple oid={} clock={} rest_ticks={}"
        " min_value={} max_value={} max_invalid_count={}",
        oid_, clock, reportClock_,
        static_cast<uint32_t>(minSampleValue_),
        static_cast<uint32_t>(maxSampleValue_), kMaxInvalidCount),
        true);
}

void SpiSensorBase::handleSpiResponse(const ResponseParams& params)
{
    const int64_t fault = paramInt(params, "fault");
    const int64_t value = paramInt(params, "value");
    if (fault) {
        handleFault(static_cast<uint32_t>(value),
                    static_cast<uint8_t>(fault));
        return;
    }
    const double temp = calcTemp(static_cast<uint32_t>(value));
    lastTemp_ = temp;
    const int64_t nextClock =
        mcu_->clock32ToClock64(
            static_cast<uint32_t>(paramInt(params, "next_clock")));
    const int64_t lastReadClock = nextClock - reportClock_;
    const double lastReadTime = mcu_->clockToPrintTime(lastReadClock);
    if (callback_)
        callback_(lastReadTime, temp);
}

void SpiSensorBase::handleFault(uint32_t /*adc*/, uint8_t /*fault*/)
{
}

void SpiSensorBase::reportFault(const std::string& msg)
{
    // logging.warning equivalent — Printer::log routes to the log sink.
    if (Printer* printer = mcu_->printer())
        printer->log("WARNING: " + msg);
}

// ---------------------------------------------------------------------------
// MAX31856
// ---------------------------------------------------------------------------

namespace {
constexpr int kMax31856Scale = 5;
constexpr double kMax31856Mult = 0.0078125;
} // namespace

MAX31856::MAX31856(ConfigWrapper& config)
    : SpiSensorBase(config, "MAX31856", buildSpiInit(config), 1)
{
}

double MAX31856::calcTemp(uint32_t adc)
{
    adc >>= kMax31856Scale;
    // Fix sign bit:
    if (adc & 0x40000)
        adc = ((adc & 0x3FFFF) + 1) * -1;
    return kMax31856Mult * static_cast<double>(adc);
}

uint32_t MAX31856::calcAdc(double temp)
{
    int32_t adc = static_cast<int32_t>(temp / kMax31856Mult + 0.5);
    adc = std::max(0, std::min(0x3FFFF, adc)) << kMax31856Scale;
    return static_cast<uint32_t>(adc);
}

void MAX31856::handleFault(uint32_t /*adc*/, uint8_t fault)
{
    if (fault & 0x80)
        reportFault("Max31856: Cold Junction Range Fault");
    if (fault & 0x40)
        reportFault("Max31856: Thermocouple Range Fault");
    if (fault & 0x20)
        reportFault("Max31856: Cold Junction High Fault");
    if (fault & 0x10)
        reportFault("Max31856: Cold Junction Low Fault");
    if (fault & 0x08)
        reportFault("Max31856: Thermocouple High Fault");
    if (fault & 0x04)
        reportFault("Max31856: Thermocouple Low Fault");
    if (fault & 0x02)
        reportFault("Max31856: Over/Under Voltage Fault");
    if (fault & 0x01)
        reportFault("Max31856: Thermocouple Open Fault");
}

std::vector<uint8_t> MAX31856::buildSpiInit(ConfigWrapper& config)
{
    // MAX31856 register constants (upstream).
    constexpr uint8_t kCr0Reg = 0x00;
    constexpr uint8_t kCr0Autoconvert = 0x80;
    constexpr uint8_t kCr0Filt50Hz = 0x01;
    constexpr uint8_t kCr1AvgSel1 = 0x00;
    constexpr uint8_t kCr1AvgSel2 = 0x10;
    constexpr uint8_t kCr1AvgSel4 = 0x20;
    constexpr uint8_t kCr1AvgSel8 = 0x30;
    constexpr uint8_t kCr1AvgSel16 = 0x70;
    constexpr uint8_t kMaskOvuv = 0x02;
    constexpr uint8_t kMaskOpen = 0x01;

    std::vector<uint8_t> cmds;
    uint8_t value = kCr0Autoconvert;
    if (config.getBoolOr("tc_use_50Hz_filter", false)
            .value_or(false))
        value |= kCr0Filt50Hz;
    cmds.push_back(0x80 + kCr0Reg);
    cmds.push_back(value);

    const auto tcType = config.getChoiceOr<std::string, int>(
        "tc_type",
        {{"B", 0b0000}, {"E", 0b0001}, {"J", 0b0010}, {"K", 0b0011},
         {"N", 0b0100}, {"R", 0b0101}, {"S", 0b0110}, {"T", 0b0111}},
        std::string("K"));
    value = static_cast<uint8_t>(*tcType);
    const auto avg = config.getChoiceOr<int, int>(
        "tc_averaging_count",
        {{1, kCr1AvgSel1}, {2, kCr1AvgSel2}, {4, kCr1AvgSel4},
         {8, kCr1AvgSel8}, {16, kCr1AvgSel16}},
        int(1));
    value |= static_cast<uint8_t>(*avg);
    // Upstream appends the CR1 value byte directly (sequential write).
    cmds.push_back(value);
    cmds.push_back(kMaskOvuv | kMaskOpen);
    return cmds;
}

// ---------------------------------------------------------------------------
// MAX31855
// ---------------------------------------------------------------------------

namespace {
constexpr int kMax31855Scale = 18;
constexpr double kMax31855Mult = 0.25;
} // namespace

MAX31855::MAX31855(ConfigWrapper& config)
    : SpiSensorBase(config, "MAX31855", {}, 0)
{
}

double MAX31855::calcTemp(uint32_t adc)
{
    adc >>= kMax31855Scale;
    if (adc & 0x2000)
        adc = ((adc & 0x1FFF) + 1) * -1;
    return kMax31855Mult * static_cast<double>(adc);
}

uint32_t MAX31855::calcAdc(double temp)
{
    int32_t adc = static_cast<int32_t>(temp / kMax31855Mult + 0.5);
    adc = std::max(0, std::min(0x1FFF, adc)) << kMax31855Scale;
    return static_cast<uint32_t>(adc);
}

void MAX31855::handleFault(uint32_t /*adc*/, uint8_t fault)
{
    if (fault & 0x1)
        reportFault("MAX31855 : Open Circuit");
    if (fault & 0x2)
        reportFault("MAX31855 : Short to GND");
    if (fault & 0x4)
        reportFault("MAX31855 : Short to Vcc");
}

// ---------------------------------------------------------------------------
// MAX6675
// ---------------------------------------------------------------------------

namespace {
constexpr int kMax6675Scale = 3;
constexpr double kMax6675Mult = 0.25;
} // namespace

MAX6675::MAX6675(ConfigWrapper& config)
    : SpiSensorBase(config, "MAX6675", {}, 0)
{
}

double MAX6675::calcTemp(uint32_t adc)
{
    adc >>= kMax6675Scale;
    if (adc & 0x2000)
        adc = ((adc & 0x1FFF) + 1) * -1;
    return kMax6675Mult * static_cast<double>(adc);
}

uint32_t MAX6675::calcAdc(double temp)
{
    int32_t adc = static_cast<int32_t>(temp / kMax6675Mult + 0.5);
    adc = std::max(0, std::min(0x1FFF, adc)) << kMax6675Scale;
    return static_cast<uint32_t>(adc);
}

void MAX6675::handleFault(uint32_t /*adc*/, uint8_t fault)
{
    if (fault & 0x02)
        reportFault("Max6675 : Device ID error");
    if (fault & 0x04)
        reportFault("Max6675 : Thermocouple Open Fault");
}

// ---------------------------------------------------------------------------
// MAX31865 (RTD)
// ---------------------------------------------------------------------------

namespace {
constexpr uint32_t kMax31865AdcMax = 1u << 15;
// Callendar-Van Dusen constants for platinum RTDs.
constexpr double kCvdA = 3.9083e-3;
constexpr double kCvdB = -5.775e-7;
} // namespace

MAX31865::MAX31865(ConfigWrapper& config)
    : SpiSensorBase(config, "MAX31865", buildSpiInit(config), 1)
{
    // Upstream computes these before SensorBase.__init__; they are only
    // consumed by calc_temp/calc_adc/handle_fault, so initializing them
    // here is equivalent.
    const double rtdNominalR =
        config.getFloatOr("rtd_nominal_r", 100., std::nullopt,
                          std::nullopt, 0.)
            .value_or(100.);
    const double rtdReferenceR =
        config.getFloatOr("rtd_reference_r", 430., std::nullopt,
                          std::nullopt, 0.)
            .value_or(430.);
    const double adcToResist =
        rtdReferenceR / static_cast<double>(kMax31865AdcMax);
    adcToResistDivNominal_ = adcToResist / rtdNominalR;
    configReg_ = buildSpiInit(config);
}

double MAX31865::calcTemp(uint32_t adc)
{
    adc >>= 1; // remove fault bit
    const double rDivNominal =
        static_cast<double>(adc) * adcToResistDivNominal_;
    // R_div_nominal = 1 + A*t + B*t^2  ->  quadratic in t.
    const double discriminant =
        std::sqrt(kCvdA * kCvdA -
                  4. * kCvdB * (1. - rDivNominal));
    return (-kCvdA + discriminant) / (2. * kCvdB);
}

uint32_t MAX31865::calcAdc(double temp)
{
    // Resistance (relative to rtd_nominal_r) via Callendar-Van Dusen.
    temp = std::min(temp, 1768.3); // Melting point of platinum
    const double rDivNominal =
        1. + kCvdA * temp + kCvdB * temp * temp;
    int32_t adc = static_cast<int32_t>(
        rDivNominal / adcToResistDivNominal_ + 0.5);
    adc = std::max(0, std::min<int32_t>(kMax31865AdcMax - 1, adc));
    adc <<= 1; // Add fault bit
    return static_cast<uint32_t>(adc);
}

void MAX31865::handleFault(uint32_t /*adc*/, uint8_t fault)
{
    if (fault & 0x80)
        reportFault("Max31865 RTD input is disconnected");
    if (fault & 0x40)
        reportFault("Max31865 RTD input is shorted");
    if (fault & 0x20)
        reportFault(
            "Max31865 VREF- is greater than 0.85 * VBIAS, FORCE- open");
    if (fault & 0x10)
        reportFault(
            "Max31865 VREF- is less than 0.85 * VBIAS, FORCE- open");
    if (fault & 0x08)
        reportFault(
            "Max31865 VRTD- is less than 0.85 * VBIAS, FORCE- open");
    if (fault & 0x04)
        reportFault("Max31865 Overvoltage or undervoltage fault");
    if (!(fault & 0xfc))
        reportFault("Max31865 Unspecified error");
    // Attempt to clear the fault
    spi_->spiSend(configReg_);
}

std::vector<uint8_t> MAX31865::buildSpiInit(ConfigWrapper& config)
{
    constexpr uint8_t kConfigReg = 0x00;
    constexpr uint8_t kConfigBias = 0x80;
    constexpr uint8_t kConfigModeAuto = 0x40;
    constexpr uint8_t kConfig3Wire = 0x10;
    constexpr uint8_t kConfigFaultClear = 0x02;
    constexpr uint8_t kConfigFilt50Hz = 0x01;

    uint8_t value = kConfigBias | kConfigModeAuto | kConfigFaultClear;
    if (config.getBoolOr("rtd_use_50Hz_filter", false)
            .value_or(false))
        value |= kConfigFilt50Hz;
    if (config.getIntOr("rtd_num_of_wires", 2)
            .value_or(2) == 3)
        value |= kConfig3Wire;
    return {static_cast<uint8_t>(0x80 + kConfigReg), value};
}

// ---------------------------------------------------------------------------
// Module registration (upstream spi_temperature.load_config)
// ---------------------------------------------------------------------------

void registerSpiTemperatureModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "spi_temperature", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto obj = config.getPrinter()->loadObject(config, "heaters");
            auto* pheaters = dynamic_cast<PrinterHeaters*>(obj.get());
            if (!pheaters)
                throw ConfigError("heaters object not available");
            pheaters->addSensorFactory(
                "MAX31856",
                [](ConfigWrapper& c) -> std::shared_ptr<TemperatureSensor> {
                    return std::make_shared<MAX31856>(c);
                });
            pheaters->addSensorFactory(
                "MAX31855",
                [](ConfigWrapper& c) -> std::shared_ptr<TemperatureSensor> {
                    return std::make_shared<MAX31855>(c);
                });
            pheaters->addSensorFactory(
                "MAX31865",
                [](ConfigWrapper& c) -> std::shared_ptr<TemperatureSensor> {
                    return std::make_shared<MAX31865>(c);
                });
            pheaters->addSensorFactory(
                "MAX6675",
                [](ConfigWrapper& c) -> std::shared_ptr<TemperatureSensor> {
                    return std::make_shared<MAX6675>(c);
                });
            return nullptr;
        });
}

} // namespace tether::klipper::host
