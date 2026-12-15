// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file TemperatureModules.cpp
 * @brief KLIPPY-040 — host port of klippy/extras/{thermistor,
 *        adc_temperature,temperature_sensor,temperature_mcu,
 *        temperature_host,temperature_combined,query_adc,error_mcu}.py
 *        (pinned Klipper commit ce7002b).
 */

#include "tether/klipper/host/TemperatureModules.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <format>
#include <set>
#include <sstream>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/SpiTemperature.hpp"
#include "tether/klipper/host/TemperatureProbe.hpp"

namespace tether::klipper::host {

namespace {

constexpr double kKelvinToCelsius = -273.15;

/// Upstream " ".join(config.get_name().split()[1:]) — everything after
/// the first whitespace-separated word, whitespace-normalized.
std::string nameAfterFirstWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word, out;
    iss >> word; // first word
    bool first = true;
    while (iss >> word) {
        if (!first)
            out += ' ';
        out += word;
        first = false;
    }
    return out;
}

/// Upstream config.get_name().split()[-1] — last whitespace word.
std::string lastWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word, last;
    while (iss >> word)
        last = word;
    return last;
}

/// Look up the 'pins' printer object.
PrinterPins* lookupPins(Printer* printer)
{
    if (!printer)
        return nullptr;
    auto obj = printer->lookupObject("pins", nullptr);
    return dynamic_cast<PrinterPins*>(obj.get());
}

/// Look up the 'gcode' dispatcher.
GcodeDispatch* lookupGcode(Printer* printer)
{
    if (!printer)
        return nullptr;
    auto obj = printer->lookupObject("gcode", nullptr);
    return dynamic_cast<GcodeDispatch*>(obj.get());
}

/// Look up the 'mcu' object.
Mcu* lookupMcuObj(Printer* printer)
{
    if (!printer)
        return nullptr;
    auto obj = printer->lookupObject("mcu", nullptr);
    return dynamic_cast<Mcu*>(obj.get());
}

/// Optional float config read: getFloatOr(name, nullopt, ...).
std::optional<double> optFloatCfg(ConfigWrapper& config,
                                  const std::string& option,
                                  std::optional<double> minval = std::nullopt,
                                  std::optional<double> maxval = std::nullopt,
                                  std::optional<double> above = std::nullopt,
                                  std::optional<double> below = std::nullopt)
{
    return config.getFloatOr(option, std::nullopt, minval, maxval, above,
                            below);
}

/// Extract int64 from a ResponseParams entry (0 when absent).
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
// adc_temperature.py — LinearInterpolate
// ---------------------------------------------------------------------------

LinearInterpolate::LinearInterpolate(
    const std::vector<std::pair<double, double>>& samples)
{
    struct Pt {
        double key, value;
    };
    std::vector<Pt> pts;
    pts.reserve(samples.size());
    for (const auto& [k, v] : samples)
        pts.push_back({k, v});
    std::sort(pts.begin(), pts.end(),
              [](const Pt& a, const Pt& b) { return a.key < b.key; });
    bool haveLast = false;
    double lastKey = 0., lastValue = 0.;
    for (const auto& p : pts) {
        if (!haveLast) {
            lastKey = p.key;
            lastValue = p.value;
            haveLast = true;
            continue;
        }
        if (p.key <= lastKey)
            throw ConfigError("duplicate value");
        const double gain = (p.value - lastValue) / (p.key - lastKey);
        const double offset = lastValue - lastKey * gain;
        if (!slopes_.empty() && slopes_.back().gain == gain &&
            slopes_.back().offset == offset) {
            lastValue = p.value;
            lastKey = p.key;
            continue;
        }
        lastValue = p.value;
        lastKey = p.key;
        keys_.push_back(p.key);
        slopes_.push_back({gain, offset});
    }
    if (keys_.empty())
        throw ConfigError("need at least two samples");
    keys_.push_back(9999999999999.);
    slopes_.push_back(slopes_.back());
}

double LinearInterpolate::interpolate(double key) const
{
    // bisect.bisect(keys, key) == upper_bound index.
    const auto it = std::upper_bound(keys_.begin(), keys_.end(), key);
    const size_t pos = static_cast<size_t>(it - keys_.begin());
    const Slope& s = slopes_[pos];
    return key * s.gain + s.offset;
}

double LinearInterpolate::reverseInterpolate(double value) const
{
    std::vector<double> values;
    values.reserve(keys_.size());
    for (size_t i = 0; i < keys_.size(); ++i)
        values.push_back(keys_[i] * slopes_[i].gain + slopes_[i].offset);
    std::vector<size_t> valid;
    if (values.front() < values[values.size() - 2]) {
        for (size_t i = 0; i < values.size(); ++i)
            if (values[i] >= value)
                valid.push_back(i);
    } else {
        for (size_t i = 0; i < values.size(); ++i)
            if (values[i] <= value)
                valid.push_back(i);
    }
    size_t idx = values.size() - 1;
    if (!valid.empty())
        idx = *std::min_element(valid.begin(), valid.end());
    const Slope& s = slopes_[idx];
    return (value - s.offset) / s.gain;
}

// ---------------------------------------------------------------------------
// thermistor.py — Thermistor
// ---------------------------------------------------------------------------

Thermistor::Thermistor(double pullup, double inlineResistor)
    : pullup_(pullup), inlineResistor_(inlineResistor)
{
}

void Thermistor::setupCoefficients(double t1, double r1, double t2,
                                   double r2, double t3, double r3,
                                   const std::string& name)
{
    const double invT1 = 1. / (t1 - kKelvinToCelsius);
    const double invT2 = 1. / (t2 - kKelvinToCelsius);
    const double invT3 = 1. / (t3 - kKelvinToCelsius);
    const double lnR1 = std::log(r1);
    const double lnR2 = std::log(r2);
    const double lnR3 = std::log(r3);
    const double ln3R1 = lnR1 * lnR1 * lnR1;
    const double ln3R2 = lnR2 * lnR2 * lnR2;
    const double ln3R3 = lnR3 * lnR3 * lnR3;

    const double invT12 = invT1 - invT2, invT13 = invT1 - invT3;
    const double lnR12 = lnR1 - lnR2, lnR13 = lnR1 - lnR3;
    const double ln3R12 = ln3R1 - ln3R2, ln3R13 = ln3R1 - ln3R3;

    c3_ = (invT12 - invT13 * lnR12 / lnR13) /
          (ln3R12 - ln3R13 * lnR12 / lnR13);
    if (c3_ <= 0.) {
        const double beta = lnR13 / invT13;
        // logging.warning("Using thermistor beta %.3f in heater %s")
        setupCoefficientsBeta(t1, r1, beta);
        (void)name;
        return;
    }
    c2_ = (invT12 - c3_ * ln3R12) / lnR12;
    c1_ = invT1 - c2_ * lnR1 - c3_ * ln3R1;
}

void Thermistor::setupCoefficientsBeta(double t1, double r1, double beta)
{
    const double invT1 = 1. / (t1 - kKelvinToCelsius);
    const double lnR1 = std::log(r1);
    c3_ = 0.;
    c2_ = 1. / beta;
    c1_ = invT1 - c2_ * lnR1;
}

double Thermistor::calcTemp(double adc)
{
    adc = std::max(.00001, std::min(.99999, adc));
    const double r = pullup_ * adc / (1.0 - adc);
    const double lnR = std::log(r - inlineResistor_);
    const double invT = c1_ + c2_ * lnR + c3_ * lnR * lnR * lnR;
    return 1.0 / invT + kKelvinToCelsius;
}

double Thermistor::calcAdc(double temp)
{
    if (temp <= kKelvinToCelsius)
        return 1.;
    const double invT = 1. / (temp - kKelvinToCelsius);
    double lnR;
    if (c3_) {
        // Solve for ln_r using Cardano's formula.
        const double y = (c1_ - invT) / (2. * c3_);
        const double x =
            std::sqrt((c2_ / (3. * c3_)) * (c2_ / (3. * c3_)) *
                          (c2_ / (3. * c3_)) +
                      y * y);
        lnR = std::cbrt(x - y) - std::cbrt(x + y);
    } else {
        lnR = (invT - c1_) / c2_;
    }
    const double r = std::exp(lnR) + inlineResistor_;
    return r / (pullup_ + r);
}

CustomThermistor customThermistor(ConfigWrapper& config)
{
    CustomThermistor out;
    out.name = nameAfterFirstWord(config.getName());
    // Upstream: all of temperatureN/resistanceN are required
    // (getfloat without default), minval=KELVIN_TO_CELSIUS / 0.
    const double t1 = config.getFloat("temperature1", kKelvinToCelsius);
    const double r1 = config.getFloat("resistance1", 0.);
    const auto beta = optFloatCfg(config, "beta", std::nullopt,
                                  std::nullopt, 0.);
    if (beta.has_value()) {
        out.params.t1 = t1;
        out.params.r1 = r1;
        out.params.beta = *beta;
        out.params.useBeta = true;
        return out;
    }
    const double t2 = config.getFloat("temperature2", kKelvinToCelsius);
    const double r2 = config.getFloat("resistance2", 0.);
    const double t3 = config.getFloat("temperature3", kKelvinToCelsius);
    const double r3 = config.getFloat("resistance3", 0.);
    // (t1,r1),(t2,r2),(t3,r3) sorted tuples.
    std::array<std::pair<double, double>, 3> pts = {{{t1, r1}, {t2, r2},
                                                   {t3, r3}}};
    std::sort(pts.begin(), pts.end());
    out.params.t1 = pts[0].first;
    out.params.r1 = pts[0].second;
    out.params.t2 = pts[1].first;
    out.params.r2 = pts[1].second;
    out.params.t3 = pts[2].first;
    out.params.r3 = pts[2].second;
    out.params.useBeta = false;
    return out;
}

std::shared_ptr<TemperatureSensor> customThermistorCreate(
    ConfigWrapper& config, const ThermistorParams& params)
{
    const double pullup =
        config.getFloatOr("pullup_resistor", 4700., std::nullopt,
                          std::nullopt, 0.)
            .value_or(4700.);
    const double inlineResistor =
        config.getFloatOr("inline_resistor", 0., 0.)
            .value_or(0.);
    auto thermistor =
        std::make_shared<Thermistor>(pullup, inlineResistor);
    if (params.useBeta)
        thermistor->setupCoefficientsBeta(params.t1, params.r1,
                                          params.beta);
    else
        thermistor->setupCoefficients(params.t1, params.r1, params.t2,
                                      params.r2, params.t3, params.r3,
                                      config.getName());
    return std::make_shared<PrinterADCtoTemperature>(config, thermistor);
}

std::shared_ptr<TemperatureSensor> printerThermistor(
    ConfigWrapper& config, const ThermistorParams& params)
{
    return customThermistorCreate(config, params);
}

// ---------------------------------------------------------------------------
// adc_temperature.py — LinearVoltage / LinearResistance
// ---------------------------------------------------------------------------

namespace {

/// Build the (adc, temp) sample list for LinearVoltage (upstream
/// LinearVoltage.__init__ filtering + error wrap happens in the ctor).
std::vector<std::pair<double, double>> voltageAdcSamples(
    ConfigWrapper& config,
    const std::vector<std::pair<double, double>>& samples)
{
    const double adcVoltage =
        config.getFloatOr("adc_voltage", 5., std::nullopt, std::nullopt,
                          0.)
            .value_or(5.);
    const double voltageOffset =
        config.getFloatOr("voltage_offset", 0.).value_or(0.);
    std::vector<std::pair<double, double>> adcSamples;
    for (const auto& [temp, volt] : samples) {
        const double adc = (volt - voltageOffset) / adcVoltage;
        if (adc < 0. || adc > 1.) {
            // logging.warning("Ignoring adc sample ...")
            continue;
        }
        adcSamples.emplace_back(adc, temp);
    }
    return adcSamples;
}

/// Build the (r, temp) sample list for LinearResistance.
std::vector<std::pair<double, double>> resistanceSamples(
    const std::vector<std::pair<double, double>>& samples)
{
    std::vector<std::pair<double, double>> rSamples;
    rSamples.reserve(samples.size());
    for (const auto& [t, r] : samples)
        rSamples.emplace_back(r, t);
    return rSamples;
}

/// Upstream wraps LinearInterpolate's ValueError as
/// "adc_temperature <err> in heater <name>".
LinearInterpolate makeLi(ConfigWrapper& config,
                         std::vector<std::pair<double, double>> samples)
{
    try {
        return LinearInterpolate(std::move(samples));
    } catch (const ConfigError& e) {
        throw ConfigError("adc_temperature " + std::string(e.what()) +
                          " in heater " + config.getName());
    }
}

} // namespace

LinearVoltage::LinearVoltage(
    ConfigWrapper& config,
    const std::vector<std::pair<double, double>>& samples)
    : li_(makeLi(config, voltageAdcSamples(config, samples)))
{
}

LinearResistance::LinearResistance(
    ConfigWrapper& config,
    const std::vector<std::pair<double, double>>& samples)
    : pullup_(config.getFloatOr("pullup_resistor", 4700., std::nullopt,
                               std::nullopt, 0.)
                  .value_or(4700.)),
      li_(makeLi(config, resistanceSamples(samples)))
{
}

double LinearResistance::calcTemp(double adc)
{
    adc = std::max(.00001, std::min(.99999, adc));
    const double r = pullup_ * adc / (1.0 - adc);
    return li_.interpolate(r);
}

double LinearResistance::calcAdc(double temp)
{
    const double r = li_.reverseInterpolate(temp);
    return r / (pullup_ + r);
}

CustomAdcSensor customAdcSensor(ConfigWrapper& config)
{
    CustomAdcSensor out;
    out.name = nameAfterFirstWord(config.getName());
    out.isVoltage =
        !config.getOr("resistance1", std::nullopt).has_value();
    const std::string valueOpt =
        out.isVoltage ? "voltage" : "resistance";
    for (int i = 1; i < 1000; ++i) {
        const std::string tName = std::format("temperature{}", i);
        const auto t = optFloatCfg(config, tName);
        if (!t.has_value())
            break;
        const double v = config.getFloat(
            std::format("{}{}", valueOpt, i));
        out.samples.emplace_back(*t, v);
    }
    return out;
}

std::shared_ptr<TemperatureSensor> customAdcSensorCreate(
    ConfigWrapper& config, const CustomAdcSensor& sensor)
{
    std::shared_ptr<AdcConverter> conv;
    if (sensor.isVoltage)
        conv = std::make_shared<LinearVoltage>(config, sensor.samples);
    else
        conv = std::make_shared<LinearResistance>(config, sensor.samples);
    return std::make_shared<PrinterADCtoTemperature>(config, conv);
}

// ---------------------------------------------------------------------------
// adc_temperature.py — default sensor tables
// ---------------------------------------------------------------------------

namespace {

using SampleTable = std::vector<std::pair<double, double>>;

const SampleTable kAD595 = {
    {0., .0027},   {10., .101},  {20., .200},  {25., .250},
    {30., .300},   {40., .401},  {50., .503},  {60., .605},
    {80., .810},   {100., 1.015}, {120., 1.219}, {140., 1.420},
    {160., 1.620}, {180., 1.817}, {200., 2.015}, {220., 2.213},
    {240., 2.413}, {260., 2.614}, {280., 2.817}, {300., 3.022},
    {320., 3.227}, {340., 3.434}, {360., 3.641}, {380., 3.849},
    {400., 4.057}, {420., 4.266}, {440., 4.476}, {460., 4.686},
    {480., 4.896},
};

const SampleTable kAD597 = {
    {0., 0.},     {10., .097},  {20., .196},  {25., .245},
    {30., .295},  {40., 0.395}, {50., 0.496}, {60., 0.598},
    {80., 0.802}, {100., 1.005}, {120., 1.207}, {140., 1.407},
    {160., 1.605}, {180., 1.801}, {200., 1.997}, {220., 2.194},
    {240., 2.392}, {260., 2.592}, {280., 2.794}, {300., 2.996},
    {320., 3.201}, {340., 3.406}, {360., 3.611}, {380., 3.817},
    {400., 4.024}, {420., 4.232}, {440., 4.440}, {460., 4.649},
    {480., 4.857}, {500., 5.066},
};

const SampleTable kAD8494 = {
    {-180, -0.714}, {-160, -0.658}, {-140, -0.594}, {-120, -0.523},
    {-100, -0.446}, {-80, -0.365},  {-60, -0.278}, {-40, -0.188},
    {-20, -0.095},  {0, 0.002},     {20, 0.1},     {25, 0.125},
    {40, 0.201},    {60, 0.303},    {80, 0.406},   {100, 0.511},
    {120, 0.617},   {140, 0.723},   {160, 0.829},  {180, 0.937},
    {200, 1.044},   {220, 1.151},   {240, 1.259},  {260, 1.366},
    {280, 1.473},   {300, 1.58},    {320, 1.687},  {340, 1.794},
    {360, 1.901},   {380, 2.008},   {400, 2.114},  {420, 2.221},
    {440, 2.328},   {460, 2.435},   {480, 2.542},  {500, 2.65},
    {520, 2.759},   {540, 2.868},   {560, 2.979},  {580, 3.09},
    {600, 3.203},   {620, 3.316},   {640, 3.431},  {660, 3.548},
    {680, 3.666},   {700, 3.786},   {720, 3.906},  {740, 4.029},
    {760, 4.152},   {780, 4.276},   {800, 4.401},  {820, 4.526},
    {840, 4.65},    {860, 4.774},   {880, 4.897},  {900, 5.018},
    {920, 5.138},   {940, 5.257},   {960, 5.374},  {980, 5.49},
    {1000, 5.606},  {1020, 5.72},   {1040, 5.833}, {1060, 5.946},
    {1080, 6.058},  {1100, 6.17},   {1120, 6.282}, {1140, 6.394},
    {1160, 6.505},  {1180, 6.616},  {1200, 6.727},
};

const SampleTable kAD8495 = {
    {-260, -0.786}, {-240, -0.774}, {-220, -0.751}, {-200, -0.719},
    {-180, -0.677}, {-160, -0.627}, {-140, -0.569}, {-120, -0.504},
    {-100, -0.432}, {-80, -0.355},  {-60, -0.272}, {-40, -0.184},
    {-20, -0.093},  {0, 0.003},     {20, 0.1},     {25, 0.125},
    {40, 0.2},      {60, 0.301},    {80, 0.402},   {100, 0.504},
    {120, 0.605},   {140, 0.705},   {160, 0.803},  {180, 0.901},
    {200, 0.999},   {220, 1.097},   {240, 1.196},  {260, 1.295},
    {280, 1.396},   {300, 1.497},   {320, 1.599},  {340, 1.701},
    {360, 1.803},   {380, 1.906},   {400, 2.01},   {420, 2.113},
    {440, 2.217},   {460, 2.321},   {480, 2.425},  {500, 2.529},
    {520, 2.634},   {540, 2.738},   {560, 2.843},  {580, 2.947},
    {600, 3.051},   {620, 3.155},   {640, 3.259},  {660, 3.362},
    {680, 3.465},   {700, 3.568},   {720, 3.67},   {740, 3.772},
    {760, 3.874},   {780, 3.975},   {800, 4.076},  {820, 4.176},
    {840, 4.275},   {860, 4.374},   {880, 4.473},  {900, 4.571},
    {920, 4.669},   {940, 4.766},   {960, 4.863},  {980, 4.959},
    {1000, 5.055},  {1020, 5.15},   {1040, 5.245}, {1060, 5.339},
    {1080, 5.432},  {1100, 5.525},  {1120, 5.617}, {1140, 5.709},
    {1160, 5.8},    {1180, 5.891},  {1200, 5.98},  {1220, 6.069},
    {1240, 6.158},  {1260, 6.245},  {1280, 6.332}, {1300, 6.418},
    {1320, 6.503},  {1340, 6.587},  {1360, 6.671}, {1380, 6.754},
};

const SampleTable kAD8496 = {
    {-180, -0.642}, {-160, -0.59},  {-140, -0.53},  {-120, -0.464},
    {-100, -0.392}, {-80, -0.315}, {-60, -0.235}, {-40, -0.15},
    {-20, -0.063},  {0, 0.027},    {20, 0.119},   {25, 0.142},
    {40, 0.213},    {60, 0.308},   {80, 0.405},   {100, 0.503},
    {120, 0.601},   {140, 0.701},  {160, 0.8},    {180, 0.9},
    {200, 1.001},   {220, 1.101},  {240, 1.201},  {260, 1.302},
    {280, 1.402},   {300, 1.502},  {320, 1.602},  {340, 1.702},
    {360, 1.801},   {380, 1.901},  {400, 2.001},  {420, 2.1},
    {440, 2.2},     {460, 2.3},    {480, 2.401},  {500, 2.502},
    {520, 2.603},   {540, 2.705},  {560, 2.808},  {580, 2.912},
    {600, 3.017},   {620, 3.124},  {640, 3.231},  {660, 3.34},
    {680, 3.451},   {700, 3.562},  {720, 3.675},  {740, 3.789},
    {760, 3.904},   {780, 4.02},   {800, 4.137},  {820, 4.254},
    {840, 4.37},    {860, 4.486},  {880, 4.6},    {900, 4.714},
    {920, 4.826},   {940, 4.937},  {960, 5.047},  {980, 5.155},
    {1000, 5.263},  {1020, 5.369}, {1040, 5.475}, {1060, 5.581},
    {1080, 5.686},  {1100, 5.79},  {1120, 5.895}, {1140, 5.999},
    {1160, 6.103}, {1180, 6.207}, {1200, 6.311},
};

const SampleTable kAD8497 = {
    {-260, -0.785}, {-240, -0.773}, {-220, -0.751}, {-200, -0.718},
    {-180, -0.676}, {-160, -0.626}, {-140, -0.568}, {-120, -0.503},
    {-100, -0.432}, {-80, -0.354},  {-60, -0.271}, {-40, -0.184},
    {-20, -0.092},  {0, 0.003},     {20, 0.101},   {25, 0.126},
    {40, 0.2},      {60, 0.301},    {80, 0.403},   {100, 0.505},
    {120, 0.605},   {140, 0.705},   {160, 0.804},  {180, 0.902},
    {200, 0.999},   {220, 1.097},   {240, 1.196},  {260, 1.296},
    {280, 1.396},   {300, 1.498},   {320, 1.599},  {340, 1.701},
    {360, 1.804},   {380, 1.907},   {400, 2.01},   {420, 2.114},
    {440, 2.218},   {460, 2.322},   {480, 2.426},  {500, 2.53},
    {520, 2.634},   {540, 2.739},   {560, 2.843},  {580, 2.948},
    {600, 3.052},   {620, 3.156},   {640, 3.259},  {660, 3.363},
    {680, 3.466},   {700, 3.569},   {720, 3.671},  {740, 3.773},
    {760, 3.874},   {780, 3.976},   {800, 4.076},  {820, 4.176},
    {840, 4.276},   {860, 4.375},   {880, 4.474},  {900, 4.572},
    {920, 4.67},    {940, 4.767},   {960, 4.863},  {980, 4.96},
    {1000, 5.055},  {1020, 5.151},  {1040, 5.245}, {1060, 5.339},
    {1080, 5.433},  {1100, 5.526},  {1120, 5.618}, {1140, 5.71},
    {1160, 5.801},  {1180, 5.891},  {1200, 5.981}, {1220, 6.07},
    {1240, 6.158},  {1260, 6.246},  {1280, 6.332}, {1300, 6.418},
    {1320, 6.503},  {1340, 6.588},  {1360, 6.671}, {1380, 6.754},
};

/// Upstream calc_pt100(base=100.): Callendar-Van Dusen.
SampleTable calcPt100(double base = 100.)
{
    constexpr double A = 3.9083e-3, B = -5.775e-7;
    SampleTable out;
    for (int t = 0; t < 500; t += 10)
        out.emplace_back(static_cast<double>(t),
                         base * (1. + A * t + B * t * t));
    return out;
}

/// Upstream calc_ina826_pt100().
SampleTable calcIna826Pt100()
{
    SampleTable out;
    for (const auto& [t, r] : calcPt100())
        out.emplace_back(t, 10. * 5. * r / (4400. + r));
    return out;
}

/// Upstream DefaultVoltageSensors / DefaultResistanceSensors.
const std::vector<std::pair<std::string, SampleTable>>&
    defaultVoltageSensors()
{
    static const std::vector<std::pair<std::string, SampleTable>> table = {
        {"AD595", kAD595},       {"AD597", kAD597},
        {"AD8494", kAD8494},     {"AD8495", kAD8495},
        {"AD8496", kAD8496},     {"AD8497", kAD8497},
        {"PT100 INA826", calcIna826Pt100()},
    };
    return table;
}

const std::vector<std::pair<std::string, SampleTable>>&
    defaultResistanceSensors()
{
    static const std::vector<std::pair<std::string, SampleTable>> table = {
        {"PT1000", calcPt100(1000.)},
    };
    return table;
}

} // namespace

// ---------------------------------------------------------------------------
// adc_temperature.py — PrinterADCtoTemperature
// ---------------------------------------------------------------------------

PrinterADCtoTemperature::PrinterADCtoTemperature(
    ConfigWrapper& config, std::shared_ptr<AdcConverter> adcConvert)
    : adcConvert_(std::move(adcConvert))
{
    // ppins.setup_pin('adc', config.get('sensor_pin'))
    Printer* printer = config.getPrinter();
    PrinterPins* ppins = lookupPins(printer);
    if (!ppins)
        throw ConfigError("pins object not available");
    auto pinObj = ppins->setupPin("adc", config.get("sensor_pin"));
    adcPinObj_ = pinObj;
    mcuAdc_ = dynamic_cast<AdcPin*>(pinObj.get());
    if (!mcuAdc_)
        throw ConfigError("sensor_pin did not produce an adc object");
    mcuAdc_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            adcCallback(samples);
        });
    // HelperTemperatureDiagnostics(config, mcu_adc, adc_convert.calc_temp)
    auto conv = adcConvert_;
    diagHelper_ = std::make_unique<HelperTemperatureDiagnostics>(
        config, mcuAdc_,
        [conv](double adc) { return conv->calcTemp(adc); });
}

void PrinterADCtoTemperature::adcCallback(
    const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    const auto& [readTime, readValue] = samples.back();
    const double temp = adcConvert_->calcTemp(readValue);
    lastTemp_ = temp;
    if (temperatureCallback_)
        temperatureCallback_(
            readTime + kSampleCount * kSampleTime, temp);
}

void PrinterADCtoTemperature::setupMinMax(double minTemp, double maxTemp)
{
    double arange[2] = {adcConvert_->calcAdc(minTemp),
                        adcConvert_->calcAdc(maxTemp)};
    const double minAdc = std::min(arange[0], arange[1]);
    const double maxAdc = std::max(arange[0], arange[1]);
    mcuAdc_->setupAdcSample(kReportTime, kSampleTime, kSampleCount,
                            1, minAdc, maxAdc, kRangeCheckCount);
    diagHelper_->setupDiagMinmax(minTemp, maxTemp, minAdc, maxAdc);
}

// ---------------------------------------------------------------------------
// adc_temperature.py — HelperTemperatureDiagnostics
// ---------------------------------------------------------------------------

HelperTemperatureDiagnostics::HelperTemperatureDiagnostics(
    ConfigWrapper& config, AdcPin* mcuAdc,
    std::function<double(double)> calcTempCb)
    : printer_(config.getPrinter())
    , name_(config.getName())
    , mcuAdc_(mcuAdc)
    , calcTempCb_(std::move(calcTempCb))
{
    // query_adc.register_adc(self.name, self.mcu_adc)
    auto queryAdcObj = printer_->loadObject(config, "query_adc");
    if (auto* q = dynamic_cast<QueryADC*>(queryAdcObj.get()))
        q->registerAdc(name_, mcuAdc_);
    // error_mcu.add_clarify("ADC out of range", self._clarify_adc_range)
    auto errObj = printer_->loadObject(config, "error_mcu");
    if (auto* e = dynamic_cast<PrinterMCUError*>(errObj.get())) {
        e->addClarify(
            "ADC out of range",
            [this](const std::string& msg,
                   const StatusMap& details) -> std::optional<std::string> {
                return clarifyAdcRange(msg, details);
            });
    }
}

void HelperTemperatureDiagnostics::setupDiagMinmax(double minTemp,
                                                   double maxTemp,
                                                   double minAdc,
                                                   double maxAdc)
{
    minTemp_ = minTemp;
    maxTemp_ = maxTemp;
    minAdc_ = minAdc;
    maxAdc_ = maxAdc;
}

std::optional<std::string> HelperTemperatureDiagnostics::clarifyAdcRange(
    const std::string& /*msg*/, const StatusMap& /*details*/)
{
    if (!minTemp_.has_value())
        return std::nullopt;
    const auto& [lastReadTime, lastValue] = mcuAdc_->getLastValue();
    if (!lastReadTime)
        return std::nullopt;
    if (lastValue >= *minAdc_ && lastValue <= *maxAdc_)
        return std::nullopt;
    std::string tempstr = "?";
    try {
        const double lastTemp = calcTempCb_(lastValue);
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.3f", lastTemp);
        tempstr = buf;
    } catch (...) {
        // logging.exception("Error in calc_temp callback")
    }
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "Sensor '%s' temperature %s not in range %.3f:%.3f",
                  name_.c_str(), tempstr.c_str(), *minTemp_, *maxTemp_);
    return std::string(buf);
}

// ---------------------------------------------------------------------------
// query_adc.py — QueryADC
// ---------------------------------------------------------------------------

QueryADC::QueryADC(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    if (auto* gcode = lookupGcode(printer_)) {
        gcode->registerCommand(
            "QUERY_ADC",
            [this](GcodeCommand& gcmd) { cmdQueryAdc(gcmd); },
            false, "Report the last value of an analog pin");
    }
}

void QueryADC::registerAdc(const std::string& name, AdcPin* mcuAdc)
{
    adc_[name] = mcuAdc;
}

void QueryADC::cmdQueryAdc(GcodeCommand& gcmd)
{
    // name = gcmd.get('NAME', None)
    std::string name;
    if (gcmd.params().find("NAME") != nullptr)
        name = gcmd.get("NAME");
    if (!adc_.count(name)) {
        std::vector<std::string> keys;
        for (const auto& [k, v] : adc_)
            keys.push_back("\"" + k + "\"");
        std::sort(keys.begin(), keys.end());
        std::string msg = "Available ADC objects: ";
        for (size_t i = 0; i < keys.size(); ++i) {
            if (i)
                msg += ", ";
            msg += keys[i];
        }
        if (gcmd.responder())
            gcmd.responder()->respondInfo(msg);
        return;
    }
    const auto& [timestamp, value] = adc_.at(name)->getLastValue();
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "ADC object \"%s\" has value %.6f (timestamp %.3f)",
                  name.c_str(), value, timestamp);
    std::string msg = buf;
    // pullup = gcmd.get_float('PULLUP', None, above=0.)
    if (gcmd.params().find("PULLUP") != nullptr) {
        const double pullup =
            gcmd.getFloat("PULLUP", 0., std::nullopt, std::nullopt, 0.);
        const double v = std::max(.00001, std::min(.99999, value));
        const double r = pullup * v / (1.0 - v);
        char rbuf[128];
        std::snprintf(rbuf, sizeof(rbuf),
                      "\n resistance %.3f (with %.0f pullup)", r,
                      pullup);
        msg += rbuf;
    }
    if (gcmd.responder())
        gcmd.responder()->respondInfo(msg);
}

// ---------------------------------------------------------------------------
// error_mcu.py — PrinterMCUError
// ---------------------------------------------------------------------------

namespace {

const char* kMessageShutdown =
    "\nOnce the underlying issue is corrected, use the\n"
    "\"FIRMWARE_RESTART\" command to reset the firmware, reload the\n"
    "config, and restart the host software.\n"
    "Printer is shutdown\n";

const char* kMessageProtocolError1 =
    "\nThis is frequently caused by running an older version of the\n"
    "firmware on the MCU(s). Fix by recompiling and flashing the\n"
    "firmware.\n";

const char* kMessageProtocolError2 =
    "\nOnce the underlying issue is corrected, use the \"RESTART\"\n"
    "command to reload the config and restart the host software.\n";

const char* kMessageMcuConnectError =
    "\nOnce the underlying issue is corrected, use the\n"
    "\"FIRMWARE_RESTART\" command to reset the firmware, reload the\n"
    "config, and restart the host software.\n"
    "Error configuring printer\n";

/// Upstream error_hint(msg) — first matching prefix hint.
std::string errorHint(const std::string& msg)
{
    struct Entry {
        std::vector<const char*> prefixes;
        const char* help;
    };
    static const Entry kEntries[] = {
        {{"Timer too close"},
         "\nThis often indicates the host computer is overloaded. Check\n"
         "for other processes consuming excessive CPU time, high swap\n"
         "usage, disk errors, overheating, unstable voltage, or\n"
         "similar system problems on the host computer."},
        {{"Missed scheduling of next "},
         "\nThis is generally indicative of an intermittent\n"
         "communication failure between micro-controller and host."},
        {{"ADC out of range"},
         "\nThis generally occurs when a heater temperature exceeds\n"
         "its configured min_temp or max_temp."},
        {{"Rescheduled timer in the past", "Stepper too far in past"},
         "\nThis generally occurs when the micro-controller has been\n"
         "requested to step at a rate higher than it is capable of\n"
         "obtaining."},
        {{"Command request"},
         "\nThis generally occurs in response to an M112 G-Code command\n"
         "or in response to an internal error in the host software."},
    };
    for (const auto& e : kEntries)
        for (const char* prefix : e.prefixes)
            if (msg.rfind(prefix, 0) == 0)
                return e.help;
    return "";
}

/// Read a string field out of an EventArgs details map.  Upstream
/// details is a dict; our analyze_shutdown args are (msg, details...)
/// where details entries are StatusValues — for MCU shutdown the
/// details dict arrives as a StatusMap value.
const StatusMap* detailsMap(const EventArgs& args, size_t index)
{
    if (index >= args.size())
        return nullptr;
    if (const auto* m = std::get_if<std::unique_ptr<StatusMap>>(
            &args[index].data))
        return m->get();
    return nullptr;
}

std::string mapString(const StatusMap& m, const std::string& key)
{
    auto it = m.items.find(key);
    if (it == m.items.end())
        return "";
    if (const auto* s = std::get_if<std::string>(&it->second.data))
        return *s;
    return "";
}

} // namespace

PrinterMCUError::PrinterMCUError(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
{
    printer_->registerEventHandler(
        "klippy:analyze_shutdown",
        [this](const EventArgs& args) -> StatusValue {
            // args[0] = msg string; args[1] = details map (when present).
            std::string msg;
            if (!args.empty())
                if (const auto* s =
                        std::get_if<std::string>(&args[0].data))
                    msg = *s;
            if (msg == "MCU shutdown") {
                checkMcuShutdown(msg, args);
            } else {
                // update_error_msg(msg, msg + message_shutdown)
                if (printer_)
                    printer_->updateErrorMsg(msg,
                                             msg + kMessageShutdown);
            }
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:notify_mcu_error",
        [this](const EventArgs& args) -> StatusValue {
            std::string msg;
            if (!args.empty())
                if (const auto* s =
                        std::get_if<std::string>(&args[0].data))
                    msg = *s;
            if (msg == "Protocol error")
                checkProtocolError(msg, args);
            else if (msg == "MCU error during connect")
                checkMcuConnectError(msg, args);
            return statusNull();
        });
}

void PrinterMCUError::addClarify(const std::string& msg,
                                 McuClarifyCallback cb)
{
    clarifyCallbacks_[msg].push_back(std::move(cb));
}

void PrinterMCUError::checkMcuShutdown(const std::string& msg,
                                      const EventArgs& args)
{
    const StatusMap* details = detailsMap(args, 1);
    if (!details)
        return;
    const std::string mcuName = mapString(*details, "mcu");
    const std::string mcuMsg = mapString(*details, "reason");
    const std::string eventType = mapString(*details, "event_type");
    std::string prefix = "MCU '" + mcuName + "' shutdown: ";
    if (eventType == "is_shutdown")
        prefix = "Previous MCU '" + mcuName + "' shutdown: ";
    const std::string hint = errorHint(mcuMsg);
    // Per-instance clarify callbacks.
    std::vector<std::string> clarify;
    auto it = clarifyCallbacks_.find(mcuMsg);
    if (it != clarifyCallbacks_.end()) {
        for (const auto& cb : it->second) {
            auto res = cb(msg, *details);
            if (res.has_value())
                clarify.push_back(*res);
        }
    }
    std::string clarifyMsg;
    if (!clarify.empty()) {
        clarifyMsg = "\n\n";
        for (const auto& c : clarify)
            clarifyMsg += c + "\n";
        clarifyMsg += "\n";
    }
    const std::string newMsg =
        prefix + mcuMsg + clarifyMsg + hint + kMessageShutdown;
    printer_->updateErrorMsg(msg, newMsg);
}

void PrinterMCUError::checkProtocolError(const std::string& msg,
                                         const EventArgs& args)
{
    const std::string hostVersion =
        printer_->startArgs().softwareVersion;
    std::vector<std::string> msgUpdate, msgUpdated;
    // lookup_objects('mcu')
    for (auto& [mcuName, obj] : printer_->lookupObjects("mcu")) {
        Mcu* mcu = dynamic_cast<Mcu*>(obj.get());
        if (!mcu)
            continue;
        // mcu.get_status()['mcu_version'] — upstream wraps in
        // try/except and skips the mcu on failure.
        std::string mcuVersion;
        try {
            StatusMap st = mcu->getStatus(printer_->reactor().monotonic());
            auto it = st.items.find("mcu_version");
            if (it == st.items.end())
                continue;
            if (const auto* s =
                    std::get_if<std::string>(&it->second.data))
                mcuVersion = *s;
            else
                continue;
        } catch (...) {
            continue;
        }
        // mcu_name.split()[-1] — last whitespace-separated word.
        const auto sp = mcuName.find_last_of(" \t");
        const std::string shortMcuName =
            sp == std::string::npos ? mcuName : mcuName.substr(sp + 1);
        if (mcuVersion != hostVersion)
            msgUpdate.push_back(shortMcuName + ": Current version " +
                                 mcuVersion);
        else
            msgUpdated.push_back(shortMcuName + ": Current version " +
                                 mcuVersion);
    }
    if (msgUpdate.empty())
        msgUpdate.push_back("<none>");
    if (msgUpdated.empty())
        msgUpdated.push_back("<none>");
    std::string newMsg = "MCU Protocol error";
    newMsg += kMessageProtocolError1;
    newMsg += "\nYour Klipper version is: " + hostVersion + "\n";
    newMsg += "MCU(s) which should be updated:\n";
    for (const auto& s : msgUpdate)
        newMsg += s + "\n";
    newMsg += "Up-to-date MCU(s):\n";
    for (const auto& s : msgUpdated)
        newMsg += s + "\n";
    newMsg += kMessageProtocolError2;
    // details['error']
    if (const StatusMap* details = detailsMap(args, 1)) {
        const std::string err = mapString(*details, "error");
        if (!err.empty())
            newMsg += err;
    }
    printer_->updateErrorMsg(msg, newMsg);
}

void PrinterMCUError::checkMcuConnectError(const std::string& msg,
                                           const EventArgs& args)
{
    std::string newMsg;
    if (const StatusMap* details = detailsMap(args, 1)) {
        const std::string err = mapString(*details, "error");
        if (!err.empty())
            newMsg = err;
    }
    newMsg += kMessageMcuConnectError;
    printer_->updateErrorMsg(msg, newMsg);
}

// ---------------------------------------------------------------------------
// temperature_sensor.py — PrinterSensorGeneric
// ---------------------------------------------------------------------------

PrinterSensorGeneric::PrinterSensorGeneric(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , name_(lastWord(config.getName()))
{
    // pheaters.setup_sensor(config)
    auto pheatersObj = printer_->loadObject(config, "heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(pheatersObj.get());
    if (!pheaters)
        throw ConfigError("heaters object not available");
    sensor_ = pheaters->setupSensor(config);
    const double minTemp =
        config.getFloatOr("min_temp", kKelvinToCelsius,
                          kKelvinToCelsius)
            .value_or(kKelvinToCelsius);
    const double maxTemp =
        config.getFloatOr("max_temp", 99999999.9, std::nullopt,
                          std::nullopt, minTemp)
            .value_or(99999999.9);
    sensor_->setupMinMax(minTemp, maxTemp);
    sensor_->setupCallback(
        [this](double readTime, double temp) {
            temperatureCallback(readTime, temp);
        });
    pheaters->registerSensor(config, this);
}

void PrinterSensorGeneric::temperatureCallback(double /*readTime*/,
                                                double temp)
{
    lastTemp_ = temp;
    if (temp) {
        measuredMin_ = std::min(measuredMin_, temp);
        measuredMax_ = std::max(measuredMax_, temp);
    }
}

StatusMap PrinterSensorGeneric::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["temperature"] =
        statusDouble(std::round(lastTemp_ * 100.) / 100.);
    res.items["measured_min_temp"] =
        statusDouble(std::round(measuredMin_ * 100.) / 100.);
    res.items["measured_max_temp"] =
        statusDouble(std::round(measuredMax_ * 100.) / 100.);
    return res;
}

std::pair<bool, std::string> PrinterSensorGeneric::stats(double /*eventtime*/)
{
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%s: temp=%.1f", name_.c_str(),
                  lastTemp_);
    return {false, buf};
}

// ---------------------------------------------------------------------------
// temperature_mcu.py — PrinterTemperatureMCU
// ---------------------------------------------------------------------------

PrinterTemperatureMCU::PrinterTemperatureMCU(ConfigWrapper& config)
{
    printer_ = config.getPrinter();
    // Read config
    mcuName_ = config.getOr("sensor_mcu", "mcu").value_or("mcu");
    temp1_ = optFloatCfg(config, "sensor_temperature1");
    if (temp1_.has_value()) {
        adc1_ = optFloatCfg(config, "sensor_adc1", 0., 1.);
        temp2_ = optFloatCfg(config, "sensor_temperature2");
        if (temp2_.has_value())
            adc2_ = optFloatCfg(config, "sensor_adc2", 0., 1.);
    }
    // Setup ADC port
    PrinterPins* ppins = lookupPins(printer_);
    if (!ppins)
        throw ConfigError("pins object not available");
    auto pinObj = ppins->setupPin(
        "adc", mcuName_ + ":ADC_TEMPERATURE");
    adcPinObj_ = pinObj;
    mcuAdc_ = dynamic_cast<AdcPin*>(pinObj.get());
    if (!mcuAdc_)
        throw ConfigError("ADC_TEMPERATURE pin did not produce an adc "
                          "object");
    mcuAdc_->setupAdcCallback(
        [this](const std::vector<AdcSample>& samples) {
            adcCallback(samples);
        });
    diagHelper_ = std::make_unique<HelperTemperatureDiagnostics>(
        config, mcuAdc_,
        [this](double adc) { return calcTemp(adc); });
    // Register callbacks
    if (printer_->startArgs().debugoutput.has_value()) {
        mcuAdc_->setupAdcSample(kReportTime, kSampleTime, kSampleCount);
        return;
    }
    printer_->registerEventHandler(
        "klippy:mcu_identify",
        [this](const EventArgs&) -> StatusValue {
            identifyTask_ = handleMcuIdentifyTask();
            return statusNull();
        });
}

void PrinterTemperatureMCU::setupMinMax(double minTemp, double maxTemp)
{
    minTemp_ = minTemp;
    maxTemp_ = maxTemp;
}

void PrinterTemperatureMCU::adcCallback(
    const std::vector<AdcSample>& samples)
{
    if (samples.empty())
        return;
    const auto& [readTime, readValue] = samples.back();
    const double temp = *baseTemperature_ + readValue * *slope_;
    lastTemp_ = temp;
    if (temperatureCallback_)
        temperatureCallback_(readTime + kSampleCount * kSampleTime, temp);
}

double PrinterTemperatureMCU::calcTemp(double adc)
{
    return *baseTemperature_ + adc * *slope_;
}

double PrinterTemperatureMCU::calcAdc(double temp)
{
    return (temp - *baseTemperature_) / *slope_;
}

double PrinterTemperatureMCU::calcBase(double temp, double adc)
{
    return temp - adc * *slope_;
}

Task<uint32_t> PrinterTemperatureMCU::read16(uint32_t addr)
{
    // params = self.debug_read_cmd.send([1, addr]); return params['val']
    protocol::ParamValue p1;
    p1.integer = 1;
    p1.isInteger = true;
    protocol::ParamValue p2;
    p2.integer = static_cast<int32_t>(addr);
    p2.isInteger = true;
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{p1, p2};
    ResponseParams params =
        co_await debugReadCmd_->send(args);
    co_return static_cast<uint32_t>(paramInt(params, "val"));
}

Task<uint32_t> PrinterTemperatureMCU::read32(uint32_t addr)
{
    protocol::ParamValue p1;
    p1.integer = 2;
    p1.isInteger = true;
    protocol::ParamValue p2;
    p2.integer = static_cast<int32_t>(addr);
    p2.isInteger = true;
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{p1, p2};
    ResponseParams params =
        co_await debugReadCmd_->send(args);
    co_return static_cast<uint32_t>(paramInt(params, "val"));
}

Task<void> PrinterTemperatureMCU::handleMcuIdentifyTask()
{
    // Obtain mcu information
    Mcu* mcu = mcuAdc_->getMcu();
    debugReadCmd_ = mcu->lookupQueryCommand(
        "debug_read order=%c addr=%u", "debug_result val=%u");
    // mcu.get_constants().get("MCU", "")
    mcuType_.clear();
    for (const auto& [k, v] : mcu->serial().constants())
        if (k == "MCU")
            if (const auto* s = std::get_if<std::string>(&v))
                mcuType_ = *s;
    // Run MCU specific configuration (upstream cfg_funcs order).
    const std::string& t = mcuType_;
    if (t.rfind("rp2", 0) == 0) {
        configRp2040();
    } else if (t.rfind("sam3", 0) == 0) {
        configSam3();
    } else if (t.rfind("sam4", 0) == 0) {
        configSam4();
    } else if (t.rfind("same70", 0) == 0) {
        configSame70();
    } else if (t.rfind("samd21", 0) == 0) {
        co_await configSamd21(0x00806030);
    } else if (t.rfind("samd51", 0) == 0 ||
               t.rfind("same5", 0) == 0) {
        co_await configSamd21(0x00800100);
    } else if (t.rfind("stm32f1", 0) == 0) {
        configStm32f1();
    } else if (t.rfind("stm32f2", 0) == 0) {
        configStm32f2();
    } else if (t.rfind("stm32f4", 0) == 0) {
        co_await configStm32f4(0x1FFF7A2C, 0x1FFF7A2E);
    } else if (t.rfind("stm32f042", 0) == 0 ||
               t.rfind("stm32f072", 0) == 0) {
        co_await configStm32f0x2();
    } else if (t.rfind("stm32f070", 0) == 0) {
        co_await configStm32f070();
    } else if (t.rfind("stm32g0", 0) == 0 ||
               t.rfind("stm32g4", 0) == 0 ||
               t.rfind("stm32l4", 0) == 0) {
        co_await configStm32g0();
    } else if (t.rfind("stm32h723", 0) == 0) {
        co_await configStm32h723();
    } else if (t.rfind("stm32h7", 0) == 0) {
        co_await configStm32h7();
    } else {
        configUnknown();
    }
    // logging.info("mcu_temperature '%s' nominal base=%.6f slope=%.6f")
    // Setup manual base/slope override
    if (temp1_.has_value()) {
        if (temp2_.has_value() && adc1_.has_value() && adc2_.has_value())
            slope_ = (*temp2_ - *temp1_) / (*adc2_ - *adc1_);
        baseTemperature_ = calcBase(*temp1_, *adc1_);
    }
    // Setup min/max checks
    const double arange[2] = {calcAdc(minTemp_), calcAdc(maxTemp_)};
    const double minAdc = std::min(arange[0], arange[1]);
    const double maxAdc = std::max(arange[0], arange[1]);
    mcuAdc_->setupAdcSample(kReportTime, kSampleTime, kSampleCount, 1,
                            minAdc, maxAdc, kRangeCheckCount);
    diagHelper_->setupDiagMinmax(minTemp_, maxTemp_, minAdc, maxAdc);
    co_return;
}

void PrinterTemperatureMCU::configUnknown()
{
    throw ConfigError("MCU temperature not supported on " + mcuType_);
}

void PrinterTemperatureMCU::configRp2040()
{
    slope_ = 3.3 / -0.001721;
    baseTemperature_ = calcBase(27., 0.706 / 3.3);
}

void PrinterTemperatureMCU::configSam3()
{
    slope_ = 3.3 / .002650;
    baseTemperature_ = calcBase(27., 0.8 / 3.3);
}

void PrinterTemperatureMCU::configSam4()
{
    slope_ = 3.3 / .004700;
    baseTemperature_ = calcBase(27., 1.44 / 3.3);
}

void PrinterTemperatureMCU::configSame70()
{
    slope_ = 3.3 / .002330;
    baseTemperature_ = calcBase(25., 0.72 / 3.3);
}

Task<void> PrinterTemperatureMCU::configSamd21(uint32_t addr)
{
    auto get1v = [](uint32_t val) {
        if (val & 0x80)
            val = 0x100 - val;
        return 1. - val / 1000.;
    };
    const uint32_t cal1 = co_await read32(addr);
    const uint32_t cal2 = co_await read32(addr + 4);
    const double roomTemp =
        ((cal1 >> 0) & 0xff) + (((cal1 >> 8) & 0xf) / 10.);
    const double hotTemp =
        ((cal1 >> 12) & 0xff) + (((cal1 >> 20) & 0xf) / 10.);
    const double room1v = get1v((cal1 >> 24) & 0xff);
    const double hot1v = get1v(cal2 & 0xff);
    const double roomAdc =
        ((cal2 >> 8) & 0xfff) * room1v / (3.3 * 4095.);
    const double hotAdc =
        ((cal2 >> 20) & 0xfff) * hot1v / (3.3 * 4095.);
    slope_ = (hotTemp - roomTemp) / (hotAdc - roomAdc);
    baseTemperature_ = calcBase(roomTemp, roomAdc);
    co_return;
}

void PrinterTemperatureMCU::configStm32f1()
{
    slope_ = 3.3 / -.004300;
    baseTemperature_ = calcBase(25., 1.43 / 3.3);
}

void PrinterTemperatureMCU::configStm32f2()
{
    slope_ = 3.3 / .002500;
    baseTemperature_ = calcBase(25., .76 / 3.3);
}

Task<void> PrinterTemperatureMCU::configStm32f4(uint32_t addr1,
                                                uint32_t addr2)
{
    const double calAdc30 = static_cast<double>(co_await read16(addr1)) /
                            4095.;
    const double calAdc110 = static_cast<double>(co_await read16(addr2)) /
                             4095.;
    slope_ = (110. - 30.) / (calAdc110 - calAdc30);
    baseTemperature_ = calcBase(30., calAdc30);
    co_return;
}

Task<void> PrinterTemperatureMCU::configStm32f0x2()
{
    co_await configStm32f4(0x1FFFF7B8, 0x1FFFF7C2);
}

Task<void> PrinterTemperatureMCU::configStm32f070()
{
    slope_ = 3.3 / -.004300;
    const double calAdc30 =
        static_cast<double>(co_await read16(0x1FFFF7B8)) / 4095.;
    baseTemperature_ = calcBase(30., calAdc30);
    co_return;
}

Task<void> PrinterTemperatureMCU::configStm32g0()
{
    const double calAdc30 =
        static_cast<double>(co_await read16(0x1FFF75A8)) * 3.0 /
        (3.3 * 4095.);
    const double calAdc130 =
        static_cast<double>(co_await read16(0x1FFF75CA)) * 3.0 /
        (3.3 * 4095.);
    slope_ = (130. - 30.) / (calAdc130 - calAdc30);
    baseTemperature_ = calcBase(30., calAdc30);
    co_return;
}

Task<void> PrinterTemperatureMCU::configStm32h723()
{
    const double calAdc30 =
        static_cast<double>(co_await read16(0x1FF1E820)) / 4095.;
    const double calAdc130 =
        static_cast<double>(co_await read16(0x1FF1E840)) / 4095.;
    slope_ = (130. - 30.) / (calAdc130 - calAdc30);
    baseTemperature_ = calcBase(30., calAdc30);
    co_return;
}

Task<void> PrinterTemperatureMCU::configStm32h7()
{
    const double calAdc30 =
        static_cast<double>(co_await read16(0x1FF1E820)) / 65535.;
    const double calAdc110 =
        static_cast<double>(co_await read16(0x1FF1E840)) / 65535.;
    slope_ = (110. - 30.) / (calAdc110 - calAdc30);
    baseTemperature_ = calcBase(30., calAdc30);
    co_return;
}

// ---------------------------------------------------------------------------
// temperature_host.py — TemperatureHost
// ---------------------------------------------------------------------------

TemperatureHost::TemperatureHost(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
    , name_(lastWord(config.getName()))
    , objectName_("temperature_host " + name_)
    , path_(config.getOr("sensor_path", kDefaultPath).value_or(
        kDefaultPath))
{
    // Upstream opens the file via aio_executor; we keep a std::ifstream
    // open for the lifetime (klippy:disconnect closes it upstream).
    if (printer_->startArgs().debugoutput.has_value())
        return;
    fileStream_.open(path_);
    if (!fileStream_)
        throw ConfigError("Unable to open temperature file '" + path_ +
                          "'");
    fileOpen_ = true;
    sampleTimer_ = reactor_->registerTimer(
        [this](double eventtime) { return samplePiTemperature(eventtime); },
        Reactor::NEVER);
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:disconnect",
        [this](const EventArgs&) -> StatusValue {
            handleDisconnect();
            return statusNull();
        });
}

void TemperatureHost::registerObject(
    const std::shared_ptr<PrinterObject>& self)
{
    printer_->addObject(objectName_, self);
}

void TemperatureHost::handleConnect()
{
    reactor_->updateTimer(sampleTimer_, Reactor::NOW);
}

void TemperatureHost::handleDisconnect()
{
    if (fileStream_.is_open())
        fileStream_.close();
    fileOpen_ = false;
}

void TemperatureHost::setupMinMax(double minTemp, double maxTemp)
{
    minTemp_ = minTemp;
    maxTemp_ = maxTemp;
}

double TemperatureHost::samplePiTemperature(double eventtime)
{
    double raw = 0.;
    try {
        fileStream_.clear();
        fileStream_.seekg(0);
        fileStream_ >> raw;
        temp_ = raw / 1000.0;
    } catch (...) {
        temp_ = 0.0;
        return Reactor::NEVER;
    }
    if (temp_ < minTemp_) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "HOST temperature %.1f below minimum temperature "
                      "of %.1f.",
                      temp_, minTemp_);
        printer_->invokeShutdown(buf);
    }
    if (temp_ > maxTemp_) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "HOST temperature %.1f above maximum temperature "
                      "of %.1f.",
                      temp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    Mcu* mcu = lookupMcuObj(printer_);
    const double measuredTime = reactor_->monotonic();
    if (callback_ && mcu) {
        const double printTime = mcu->estimatedPrintTime(measuredTime);
        callback_(printTime, temp_);
    }
    (void)eventtime;
    return measuredTime + kReportTime;
}

StatusMap TemperatureHost::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["temperature"] =
        statusDouble(std::round(temp_ * 100.) / 100.);
    return res;
}

// ---------------------------------------------------------------------------
// temperature_combined.py — PrinterSensorCombined
// ---------------------------------------------------------------------------

PrinterSensorCombined::PrinterSensorCombined(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , reactor_(&printer_->reactor())
    , name_(lastWord(config.getName()))
    , objectName_("temperature_combined " + name_)
{
    sensorNames_ = config.getList("sensor_list");
    // upstream config.getfloat('maximum_deviation', above=0.) — required
    maxDeviation_ =
        config.getFloat("maximum_deviation", std::nullopt, std::nullopt,
                        0.);
    // algos = {'min': min, 'max': max, 'mean': mean}
    const auto mode = config.getChoice<std::string, int>(
        "combination_method",
        {{"min", 0}, {"max", 1}, {"mean", 2}});
    applyMode_ = static_cast<CombinationMethod>(mode);
    updateTimer_ = reactor_->registerTimer(
        [this](double eventtime) {
            return temperatureUpdateEvent(eventtime);
        },
        Reactor::NEVER);
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) -> StatusValue {
            handleReady();
            return statusNull();
        });
}

void PrinterSensorCombined::registerObject(
    const std::shared_ptr<PrinterObject>& self)
{
    printer_->addObject(objectName_, self);
}

void PrinterSensorCombined::handleConnect()
{
    for (const auto& sensorName : sensorNames_) {
        auto obj = printer_->lookupObject(sensorName, nullptr);
        auto* po = dynamic_cast<PrinterObject*>(obj.get());
        if (!po || !po->hasGetStatus()) {
            throw ConfigError("'" + sensorName +
                              "' does not have a status.");
        }
        StatusMap status =
            po->getStatus(reactor_->monotonic());
        auto it = status.items.find("temperature");
        if (it == status.items.end()) {
            throw ConfigError("'" + sensorName +
                              "' does not report a temperature.");
        }
        // Temperature monitor (null temperature) unsupported.
        if (std::holds_alternative<std::monostate>(it->second.data)) {
            throw ConfigError("Temperature monitor '" + sensorName +
                              "' is not supported");
        }
        sensors_.push_back(po);
    }
}

void PrinterSensorCombined::handleReady()
{
    reactor_->updateTimer(updateTimer_, reactor_->monotonic() + 1.);
}

void PrinterSensorCombined::setupMinMax(double minTemp, double maxTemp)
{
    minTemp_ = minTemp;
    maxTemp_ = maxTemp;
}

std::optional<double> PrinterSensorCombined::applyMode(
    CombinationMethod mode, const std::vector<double>& values)
{
    if (values.empty())
        return std::nullopt;
    switch (mode) {
    case CombinationMethod::kMin:
        return *std::min_element(values.begin(), values.end());
    case CombinationMethod::kMax:
        return *std::max_element(values.begin(), values.end());
    case CombinationMethod::kMean: {
        double sum = 0.;
        for (double v : values)
            sum += v;
        return sum / values.size();
    }
    }
    return std::nullopt;
}

void PrinterSensorCombined::updateTemp(double eventtime)
{
    std::vector<double> values;
    for (auto* sensor : sensors_) {
        StatusMap st = sensor->getStatus(eventtime);
        auto it = st.items.find("temperature");
        double t = 0.;
        if (it != st.items.end()) {
            if (const auto* d = std::get_if<double>(&it->second.data))
                t = *d;
            else if (const auto* i =
                         std::get_if<int64_t>(&it->second.data))
                t = static_cast<double>(*i);
        }
        values.push_back(t);
    }
    if (!values.empty()) {
        const double vmax = *std::max_element(values.begin(), values.end());
        const double vmin = *std::min_element(values.begin(), values.end());
        if ((vmax - vmin) > maxDeviation_) {
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "COMBINED SENSOR maximum deviation exceeded "
                          "limit of %.1f, max sensor value %.1f, min "
                          "sensor value %.1f.",
                          maxDeviation_, vmax, vmin);
            printer_->invokeShutdown(buf);
        }
    }
    const auto temp = applyMode(applyMode_, values);
    if (temp.has_value() && *temp != 0.)
        lastTemp_ = *temp;
}

void PrinterSensorCombined::updateAdditional(double eventtime)
{
    std::vector<double> hums, press, gas;
    for (auto* sensor : sensors_) {
        StatusMap st = sensor->getStatus(eventtime);
        auto getNum = [&st](const char* key) -> std::optional<double> {
            auto it = st.items.find(key);
            if (it == st.items.end())
                return std::nullopt;
            if (const auto* d = std::get_if<double>(&it->second.data))
                return *d;
            if (const auto* i = std::get_if<int64_t>(&it->second.data))
                return static_cast<double>(*i);
            return std::nullopt;
        };
        if (auto v = getNum("humidity"))
            hums.push_back(*v);
        if (auto v = getNum("pressure"))
            press.push_back(*v);
        if (auto v = getNum("gas"))
            gas.push_back(*v);
    }
    if (auto v = applyMode(applyMode_, hums); v && *v != 0.)
        humidity_ = *v;
    if (auto v = applyMode(applyMode_, press); v && *v != 0.)
        pressure_ = *v;
    if (auto v = applyMode(applyMode_, gas); v && *v != 0.)
        gas_ = *v;
}

double PrinterSensorCombined::temperatureUpdateEvent(double eventtime)
{
    updateTemp(eventtime);
    updateAdditional(eventtime);
    if (lastTemp_ < minTemp_) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "COMBINED SENSOR temperature %.1f below minimum "
                      "temperature of %.1f.",
                      lastTemp_, minTemp_);
        printer_->invokeShutdown(buf);
    }
    if (lastTemp_ > maxTemp_) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "COMBINED SENSOR temperature %.1f above maximum "
                      "temperature of %.1f.",
                      lastTemp_, maxTemp_);
        printer_->invokeShutdown(buf);
    }
    Mcu* mcu = lookupMcuObj(printer_);
    const double measuredTime = reactor_->monotonic();
    if (temperatureCallback_ && mcu) {
        const double printTime = mcu->estimatedPrintTime(measuredTime);
        temperatureCallback_(printTime, lastTemp_);
    }
    return measuredTime + kReportTime;
}

StatusMap PrinterSensorCombined::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["temperature"] =
        statusDouble(std::round(lastTemp_ * 100.) / 100.);
    if (humidity_.has_value())
        res.items["humidity"] = statusDouble(*humidity_);
    if (pressure_.has_value())
        res.items["pressure"] = statusDouble(*pressure_);
    if (gas_.has_value())
        res.items["gas"] = statusDouble(*gas_);
    return res;
}

std::pair<bool, std::string> PrinterSensorCombined::stats(
    double /*eventtime*/)
{
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%s: temp=%.1f", name_.c_str(),
                  lastTemp_);
    return {false, buf};
}

// ---------------------------------------------------------------------------
// temperature_sensors.cfg (embedded)
// ---------------------------------------------------------------------------

const char* defaultTemperatureSensorsConfig()
{
    // Upstream klippy/extras/temperature_sensors.cfg verbatim: the
    // environment-sensor module sections only register sensor factories
    // (KLIPPY-063), so they load without i2c/spi configuration.
    return R"CFG(# This file loads the default temperature sensors.

########################################
# Module loading
########################################

# Load "PT1000", "PT100 INA826", "AD595", "AD597", "AD8494", "AD8495",
# "AD8496", and "AD8497" sensors
[adc_temperature]

# Load "BME280" sensor
[bme280]

# Load "DS18B20" sensor
[ds18b20]

# Load "SI7013", "SI7020", "SI7021", "SHT21", and "HTU21D" sensors
[htu21d]

[sht3x]

# Load "AHT10"
[aht10]

# Load "LM75" sensor
[lm75]

# Load "MAX6675", "MAX31855", "MAX31856", and "MAX31865" sensors
[spi_temperature]

# Load "temperature_host" sensor
[temperature_host]

# Load "temperature_mcu" sensor
[temperature_mcu]

# Load "temperature_combined" sensor
[temperature_combined]


########################################
# Default thermistors
########################################

# Definition from (20211101): https://download.lulzbot.com/retail_parts/Completed_Parts/100k_Semitech_GT2_Thermistor_KT-EL0059/GT-2-glass-thermistors.pdf
[thermistor ATC Semitec 104GT-2]
temperature1: 20
resistance1: 126800
temperature2: 150
resistance2: 1360
temperature3: 300
resistance3: 80.65

# Definition from (20211112): https://atcsemitec.co.uk/wp-content/uploads/2019/01/Semitec-NT-4-Glass-NTC-Thermistor.pdf
[thermistor ATC Semitec 104NT-4-R025H42G]
temperature1: 25
resistance1: 100000
temperature2: 160
resistance2: 1074
temperature3: 300
resistance3: 82.78

# Definition from (20211101): https://www.tdk-electronics.tdk.com/inf/50/db/ntc_09/Glass_enc_Sensors__B57560__G560__G1560.pdf
# (B57560G104 is same definition as B57560G1104)
[thermistor EPCOS 100K B57560G104F]
temperature1: 25
resistance1: 100000
temperature2: 150
resistance2: 1641.9
temperature3: 250
resistance3: 226.15

# Definition from (20211101): https://www.keenovo.com/NTC-Thermistor-R-T-Table.pdf
[thermistor Generic 3950]
temperature1: 25
resistance1: 100000
temperature2: 150
resistance2: 1770
temperature3: 250
resistance3: 230

# Definition from (20211101): https://www.sliceengineering.com/products/thermistor-high-temperature and https://docs.google.com/spreadsheets/d/1904x5JK-Sup-cX5DqHiiZWaFVTK6_PQBFxgi_6yXEJw/edit#gid=0
[thermistor SliceEngineering 450]
temperature1: 25
resistance1: 500000
temperature2: 200
resistance2: 3734
temperature3: 400
resistance3: 240

# Definition from (20211101): https://product.tdk.com/system/files/dam/doc/product/sensor/ntc/chip-ntc-thermistor/rt_sheets/ntcg104lh104jt1.csv
[thermistor TDK NTCG104LH104JT1]
temperature1: 25
resistance1: 100000
temperature2: 50
resistance2: 31230
temperature3: 125
resistance3: 2066

# Definition from (20211101): https://sensing.honeywell.com/135-104lag-j01-thermistors
[thermistor Honeywell 100K 135-104LAG-J01]
temperature1: 25
resistance1: 100000
beta: 3974

# Definition from description of Marlin "thermistor 75"
[thermistor NTC 100K MGB18-104F39050L32]
temperature1: 25
resistance1: 100000
beta: 4100
)CFG";
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// Module registration (upstream load_config / load_config_prefix)
// ---------------------------------------------------------------------------

namespace {

/// Shared helper: load the 'heaters' object and return it as
/// PrinterHeaters* (throws ConfigError when unavailable, matching
/// upstream config.get_printer().load_object(config, "heaters")).
PrinterHeaters* loadHeatersObj(ConfigWrapper& config)
{
    auto obj = config.getPrinter()->loadObject(config, "heaters");
    auto* pheaters = dynamic_cast<PrinterHeaters*>(obj.get());
    if (!pheaters)
        throw ConfigError("heaters object not available");
    return pheaters;
}

} // namespace

void registerTemperatureModules(ModuleRegistry& registry)
{
    // adc_temperature.load_config — registers the default voltage and
    // resistance sensor factories; returns None upstream.
    registry.registerModule(
        "adc_temperature", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto* pheaters = loadHeatersObj(config);
            for (const auto& [sensorType, samples] :
                 defaultVoltageSensors()) {
                pheaters->addSensorFactory(
                    sensorType,
                    [samples](ConfigWrapper& c)
                        -> std::shared_ptr<TemperatureSensor> {
                        return std::make_shared<PrinterADCtoTemperature>(
                            c, std::make_shared<LinearVoltage>(c,
                                                               samples));
                    });
            }
            for (const auto& [sensorType, samples] :
                 defaultResistanceSensors()) {
                pheaters->addSensorFactory(
                    sensorType,
                    [samples](ConfigWrapper& c)
                        -> std::shared_ptr<TemperatureSensor> {
                        return std::make_shared<PrinterADCtoTemperature>(
                            c, std::make_shared<LinearResistance>(
                                   c, samples));
                    });
            }
            return nullptr;
        },
        // adc_temperature.load_config_prefix — custom [adc_temperature
        // NAME] sections.
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            CustomAdcSensor sensor = customAdcSensor(config);
            loadHeatersObj(config)->addSensorFactory(
                sensor.name,
                [sensor](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    return customAdcSensorCreate(c, sensor);
                });
            return nullptr;
        });

    // thermistor.load_config_prefix — custom [thermistor NAME] sections.
    registry.registerModule(
        "thermistor", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            CustomThermistor thermistor = customThermistor(config);
            loadHeatersObj(config)->addSensorFactory(
                thermistor.name,
                [params = thermistor.params](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    return customThermistorCreate(c, params);
                });
            return nullptr;
        });

    // temperature_sensor.load_config_prefix — standalone
    // [temperature_sensor NAME] objects.
    registry.registerModule(
        "temperature_sensor", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterSensorGeneric>(config);
        });

    // temperature_host.load_config — sensor factory; the produced
    // object also registers itself as "temperature_host <name>".
    registry.registerModule(
        "temperature_host", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            loadHeatersObj(config)->addSensorFactory(
                "temperature_host",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = std::make_shared<TemperatureHost>(c);
                    obj->registerObject(obj);
                    return obj;
                });
            return nullptr;
        });

    // temperature_combined.load_config.
    registry.registerModule(
        "temperature_combined", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            loadHeatersObj(config)->addSensorFactory(
                "temperature_combined",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    auto obj = std::make_shared<PrinterSensorCombined>(c);
                    obj->registerObject(obj);
                    return obj;
                });
            return nullptr;
        });

    // temperature_mcu.load_config.
    registry.registerModule(
        "temperature_mcu", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            loadHeatersObj(config)->addSensorFactory(
                "temperature_mcu",
                [](ConfigWrapper& c)
                    -> std::shared_ptr<TemperatureSensor> {
                    return std::make_shared<PrinterTemperatureMCU>(c);
                });
            return nullptr;
        });

    // query_adc.load_config — returns the QueryADC object.
    registry.registerModule(
        "query_adc", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<QueryADC>(config);
        });

    // error_mcu.load_config — returns the PrinterMCUError object.
    registry.registerModule(
        "error_mcu", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterMCUError>(config);
        });

    // spi_temperature.load_config — MAX31856/31855/6675/31865
    // thermocouple/RTD sensor factories (KLIPPY-040).
    registerSpiTemperatureModule(registry);

    // temperature_probe.load_config_prefix — probe temperature sensor
    // and eddy-probe drift compensation (KLIPPY-040).
    registerTemperatureProbeModule(registry);
}

} // namespace tether::klipper::host
