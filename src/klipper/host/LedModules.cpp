// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file LedModules.cpp
 * @brief Master port of the upstream LED modules (KLIPPY-066), pinned
 *        Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb:
 *
 *  - klippy/extras/led.py       — LEDHelper + PrinterPWMLED ([led <name>])
 *  - klippy/extras/neopixel.py  — PrinterNeoPixel   ([neopixel <name>])
 *  - klippy/extras/dotstar.py   — PrinterDotstar    ([dotstar <name>])
 *  - klippy/extras/pca9533.py   — PCA9533           ([pca9533 <name>])
 *  - klippy/extras/pca9632.py   — PCA9632           ([pca9632 <name>])
 */

#include "tether/klipper/host/LedModules.hpp"

#include <tether/klipper/host/GcodeCommand.hpp>
#include <tether/klipper/host/GcodeDispatch.hpp>
#include <tether/klipper/host/Errors.hpp>
#include <tether/klipper/host/Mcu.hpp>
#include <tether/klipper/host/ModuleRegistry.hpp>
#include <tether/klipper/host/OutputPin.hpp>
#include <tether/klipper/host/Printer.hpp>
#include <tether/klipper/host/ToolHead.hpp>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <format>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace tether::klipper::host {

namespace {

/// Upstream BACKGROUND_PRIORITY_CLOCK (neopixel/dotstar/pca* reqclock).
constexpr int64_t kBackgroundPriorityClock =
    static_cast<int64_t>(0x7fffffff00000000LL);

/// Upstream neopixel.BIT_MAX_TIME / RESET_MIN_TIME.
constexpr double kBitMaxTime = 0.000004;
constexpr double kResetMinTime = 0.000050;
/// Upstream neopixel.MAX_MCU_SIZE.
constexpr size_t kMaxMcuSize = 500;

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

protocol::ParamValue pb(const std::vector<uint8_t>& bytes)
{
    protocol::ParamValue pv;
    pv.bytes = bytes;
    pv.isInteger = false;
    return pv;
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

/// Upstream float(text) for template output — full-string parse.
double parseTemplateFloat(const std::string& text)
{
    const char* begin = text.c_str();
    char* end = nullptr;
    errno = 0;
    const double v = std::strtod(begin, &end);
    if (end == begin || errno == ERANGE)
        throw std::invalid_argument("not a float");
    while (*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r' ||
           *end == '\f' || *end == '\v')
        ++end;
    if (*end != '\0')
        throw std::invalid_argument("trailing characters");
    return v;
}

/// Python str.split(',', maxsplit) — at most `maxsplit` separators.
std::vector<std::string> splitCommaMax(const std::string& text,
                                       size_t maxsplit)
{
    std::vector<std::string> out;
    size_t start = 0;
    for (size_t i = 0; i < maxsplit; ++i) {
        const size_t pos = text.find(',', start);
        if (pos == std::string::npos)
            break;
        out.push_back(text.substr(start, pos - start));
        start = pos + 1;
    }
    out.push_back(text.substr(start));
    return out;
}

GcodeDispatch* lookupGcode(Printer* printer)
{
    auto obj = printer->lookupObject("gcode", nullptr);
    return obj ? dynamic_cast<GcodeDispatch*>(obj.get()) : nullptr;
}

PrinterPins* lookupPins(Printer* printer)
{
    auto obj = printer->lookupObject("pins", nullptr);
    auto* pins = dynamic_cast<PrinterPins*>(obj.get());
    if (pins == nullptr)
        throw ConfigError("pins object not available");
    return pins;
}

/// Upstream int(v * 255. + .5) for a 0..1 channel value.
uint8_t byteFromUnit(double v)
{
    return static_cast<uint8_t>(static_cast<int>(v * 255. + .5));
}

/// Truthiness of a decoded response parameter (upstream params['success']).
bool paramTruthy(const ResponseParams& params, const char* name)
{
    auto it = params.items.find(name);
    if (it == params.items.end())
        return false;
    return std::visit(
        [](const auto& v) -> bool {
            using T = std::decay_t<decltype(v)>;
            if constexpr (std::is_same_v<T, bool>)
                return v;
            else if constexpr (std::is_same_v<T, int64_t>)
                return v != 0;
            else if constexpr (std::is_same_v<T, double>)
                return v != 0.;
            else if constexpr (std::is_same_v<T, std::string>)
                return !v.empty();
            else
                return false;
        },
        it->second.data);
}

/**
 * Defer `fn` until the module's MCU configuration commands exist —
 * models upstream's blocking klippy:connect ordering (which runs after
 * the whole config exchange) in the asynchronous master connect flow.
 * Fires exactly once: immediately when the MCU is already configured,
 * otherwise on klippy:connect once finalized or via the MCU post-init
 * callback (whichever lands first).
 */
void afterMcuConfigured(Mcu& mcu, Printer& printer,
                        std::function<void()> fn)
{
    auto fired = std::make_shared<bool>(false);
    auto run = [fired, fn = std::move(fn)]() {
        if (*fired)
            return;
        *fired = true;
        fn();
    };
    if (mcu.isConfigFinalized()) {
        run();
        return;
    }
    printer.registerEventHandler(
        "klippy:connect", [&mcu, run](const EventArgs&) -> StatusValue {
            if (mcu.isConfigFinalized())
                run();
            return statusNull();
        });
    mcu.registerPostInitCallback(run);
}

/// config.getfloat(name, fallback, minval=, maxval=, above=, below=).
double cfgFloat(ConfigWrapper& config, const char* name, double fallback,
                std::optional<double> minval = std::nullopt,
                std::optional<double> maxval = std::nullopt,
                std::optional<double> above = std::nullopt,
                std::optional<double> below = std::nullopt)
{
    return config
        .getFloatOr(name, fallback, minval, maxval, above, below)
        .value_or(fallback);
}

} // namespace

// ---------------------------------------------------------------------------
// led.py — LEDHelper
// ---------------------------------------------------------------------------

LedHelper::LedHelper(ConfigWrapper& config, UpdateFunc updateFunc,
                     size_t ledCount)
    : printer_(config.getPrinter())
    , updateFunc_(std::move(updateFunc))
    , ledCount_(ledCount)
    , ledName_(lastWord(config.getName()))
{
    // Initial color
    const LedHelper::Color initial{
        cfgFloat(config, "initial_RED", 0., 0., 1.),
        cfgFloat(config, "initial_GREEN", 0., 0., 1.),
        cfgFloat(config, "initial_BLUE", 0., 0., 1.),
        cfgFloat(config, "initial_WHITE", 0., 0., 1.),
    };
    ledState_.assign(ledCount_, initial);

    // Support setting an led template
    templateEval_ = lookupTemplateEvaluator(config);
    tcallbacks_.resize(ledCount_);
    for (size_t i = 0; i < ledCount_; ++i) {
        tcallbacks_[i] = [this, i](const std::string& text) {
            templateUpdate(i + 1, text);
        };
    }

    // Register commands
    auto* gcode = lookupGcode(printer_);
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_LED", "LED", ledName_,
        [this](GcodeCommand& gcmd) { cmdSetLed(gcmd); },
        "Set the color of an LED");
    gcode->registerMuxCommand(
        "SET_LED_TEMPLATE", "LED", ledName_,
        [this](GcodeCommand& gcmd) { cmdSetLedTemplate(gcmd); },
        "Assign a display_template to an LED");
}

StatusMap LedHelper::getStatus() const
{
    StatusList leds;
    leds.items.reserve(ledState_.size());
    for (const auto& color : ledState_) {
        StatusList comps;
        comps.items.reserve(color.size());
        for (double v : color)
            comps.items.push_back(statusDouble(v));
        leds.items.push_back(StatusValue(std::move(comps)));
    }
    StatusMap result;
    result.items["color_data"] = StatusValue(std::move(leds));
    return result;
}

void LedHelper::setColor(std::optional<size_t> index, const Color& color)
{
    if (!index.has_value()) {
        LedState newState(ledCount_, color);
        if (ledState_ == newState)
            return;
        ledState_ = std::move(newState);
    } else {
        const size_t i = *index - 1;
        if (i >= ledState_.size() || ledState_[i] == color)
            return;
        ledState_[i] = color;
    }
    needTransmit_ = true;
}

void LedHelper::templateUpdate(size_t index, const std::string& text)
{
    std::vector<double> parts;
    try {
        // Upstream: [max(0., min(1., float(f))) for f in
        //           text.split(',', 4)] — any float() failure discards
        //           the whole list.
        for (const auto& token : splitCommaMax(text, 4)) {
            const double v = parseTemplateFloat(token);
            parts.push_back(std::clamp(v, 0., 1.));
        }
    } catch (const std::exception&) {
        printer_->log("led template render error");
        parts.clear();
    }
    if (parts.size() < 4)
        parts.resize(4, 0.);
    setColor(index, parts);
}

void LedHelper::checkTransmit(std::optional<double> printTime)
{
    if (!needTransmit_.exchange(false))
        return;
    // Just avoid any race conditions — upstream snapshots led_state.
    const LedState ledState = ledState_;
    printer_->reactor().registerCallback(
        [this, ledState, printTime](double /*eventtime*/) {
            try {
                updateFunc_(ledState, printTime);
            } catch (const std::exception& e) {
                printer_->log(std::string("led update transmit error: ") +
                              e.what());
            }
        });
}

void LedHelper::cmdSetLed(GcodeCommand& gcmd)
{
    // Parse parameters
    const double red = gcmd.getFloat("RED", 0., 0., 1.);
    const double green = gcmd.getFloat("GREEN", 0., 0., 1.);
    const double blue = gcmd.getFloat("BLUE", 0., 0., 1.);
    const double white = gcmd.getFloat("WHITE", 0., 0., 1.);
    std::optional<size_t> index;
    if (gcmd.params().find("INDEX") != nullptr)
        index = static_cast<size_t>(
            gcmd.getInt("INDEX", 1, 1, static_cast<int64_t>(ledCount_)));
    const int64_t transmit = gcmd.getInt("TRANSMIT", 1);
    const int64_t sync = gcmd.getInt("SYNC", 1);
    const Color color{red, green, blue, white};

    // Update and transmit data
    auto lookaheadBgfunc = [this, index, color,
                            transmit](std::optional<double> printTime) {
        setColor(index, color);
        if (transmit != 0)
            checkTransmit(printTime);
    };
    if (sync != 0) {
        // Sync LED Update with print time and send
        auto toolheadObj = printer_->lookupObject("toolhead", nullptr);
        auto* toolhead = dynamic_cast<ToolHead*>(toolheadObj.get());
        if (toolhead == nullptr)
            throw CommandError("toolhead object not available");
        toolhead->registerLookaheadCallback(
            [lookaheadBgfunc](double printTime) {
                lookaheadBgfunc(printTime);
            });
    } else {
        // Send update now (so as not to wake toolhead and reset
        // idle_timeout)
        lookaheadBgfunc(std::nullopt);
    }
}

void LedHelper::cmdSetLedTemplate(GcodeCommand& gcmd)
{
    std::optional<size_t> index;
    if (gcmd.params().find("INDEX") != nullptr)
        index = static_cast<size_t>(
            gcmd.getInt("INDEX", 1, 1, static_cast<int64_t>(ledCount_)));
    auto flush = [this]() { checkTransmit(); };
    if (index.has_value()) {
        const size_t i = *index - 1;
        templateEval_->setTemplate(&tcallbacks_[i], gcmd, tcallbacks_[i],
                                   flush);
    } else {
        for (size_t i = 0; i < ledCount_; ++i)
            templateEval_->setTemplate(&tcallbacks_[i], gcmd, tcallbacks_[i],
                                       flush);
    }
}

// ---------------------------------------------------------------------------
// led.py — PrinterPWMLED ([led <name>])
// ---------------------------------------------------------------------------

PrinterPwmLed::PrinterPwmLed(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , helper_(config,
              [this](const LedHelper::LedState& s,
                     std::optional<double> pt) { updateLeds(s, pt); },
              1)
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);

    // Upstream: printer.lookup_object('mcu').max_nominal_duration()
    auto mcuObj = printer->lookupObject("mcu", nullptr);
    auto* primaryMcu = dynamic_cast<Mcu*>(mcuObj.get());
    if (primaryMcu == nullptr)
        throw ConfigError("mcu object not available");
    const double maxDuration = primaryMcu->maxNominalDuration();
    const double cycleTime =
        cfgFloat(config, "cycle_time", 0.010, std::nullopt, maxDuration,
                 0.);
    const bool hardwarePwm =
        config.getBoolOr("hardware_pwm", false).value_or(false);

    static const char* kNames[] = {"red", "green", "blue", "white"};
    for (int i = 0; i < 4; ++i) {
        auto pinDesc = config.getOr(std::string(kNames[i]) + "_pin",
                                    std::nullopt);
        if (!pinDesc.has_value())
            continue;
        auto pinObj = ppins.setupPin("pwm", *pinDesc);
        auto pin = std::dynamic_pointer_cast<IPin>(pinObj);
        if (!pin)
            throw PinError("pin '" + *pinDesc +
                           "' is not a pwm capable pin");
        pin->setupMaxDuration(0.);
        pin->setupCycleTime(cycleTime, hardwarePwm);
        pins_.push_back({i, pin});
    }
    if (pins_.empty())
        throw ConfigError("No LED pin definitions found in '" +
                          config.getName() + "'");

    // Initialize color data
    prevColor_ = helper_.state()[0];
    for (auto& [idx, pin] : pins_)
        pin->setupStartValue(prevColor_[idx], 0.);
}

StatusMap PrinterPwmLed::getStatus(double eventtime)
{
    (void)eventtime;
    return helper_.getStatus();
}

void PrinterPwmLed::updateLeds(const LedHelper::LedState& ledState,
                               std::optional<double> printTime)
{
    Mcu* mcu = pins_[0].pin->getMcu();
    const double minSchedTime = mcu->minScheduleTime();
    double pt;
    if (!printTime.has_value()) {
        const double eventtime = getPrinter()->reactor().monotonic();
        pt = mcu->estimatedPrintTime(eventtime) + minSchedTime;
    } else {
        pt = *printTime;
    }
    pt = std::max(pt, lastPrintTime_ + minSchedTime);
    const LedHelper::Color& color = ledState[0];
    for (auto& [idx, pin] : pins_) {
        if (prevColor_[idx] != color[idx]) {
            pin->setPwm(pt, color[idx]);
            lastPrintTime_ = pt;
        }
    }
    prevColor_ = color;
}

// ---------------------------------------------------------------------------
// neopixel.py — PrinterNeoPixel ([neopixel <name>])
// ---------------------------------------------------------------------------

PrinterNeopixel::PrinterNeopixel(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , chainCount_(static_cast<size_t>(
          config.getIntOr("chain_count", 1, 1).value_or(1)))
    , helper_(config,
              [this](const LedHelper::LedState& s,
                     std::optional<double> pt) { updateLeds(s, pt); },
              chainCount_)
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);

    // Configure neopixel
    const PinParams pinParams = ppins.lookupPin(config.get("pin"));
    mcu_ = dynamic_cast<Mcu*>(pinParams.chip);
    if (mcu_ == nullptr)
        throw PinError("neopixel pin chip '" + pinParams.chipName +
                       "' is not an MCU");
    oid_ = mcu_->createOid();
    pin_ = pinParams.pin;
    mcu_->registerConfigCallback([this]() { buildConfig(); });

    // Build color map
    auto colorOrder =
        config.getListOr("color_order",
                         std::vector<std::string>{"GRB"})
            .value_or(std::vector<std::string>{"GRB"});
    if (colorOrder.size() == 1)
        colorOrder.assign(chainCount_, colorOrder[0]);
    if (colorOrder.size() != chainCount_)
        throw ConfigError("color_order does not match chain_count");
    std::vector<std::pair<int, int>> colorIndexes;
    for (size_t lidx = 0; lidx < colorOrder.size(); ++lidx) {
        const std::string& co = colorOrder[lidx];
        std::string sorted = co;
        std::sort(sorted.begin(), sorted.end());
        if (sorted != "BGR" && sorted != "BGRW")
            throw ConfigError("Invalid color_order '" + co + "'");
        for (char c : co) {
            const size_t cidx = std::string("RGBW").find(c);
            colorIndexes.emplace_back(static_cast<int>(lidx),
                                      static_cast<int>(cidx));
        }
    }
    // color_map = list(enumerate(color_indexes))
    for (size_t cdidx = 0; cdidx < colorIndexes.size(); ++cdidx)
        colorMap_.push_back(colorIndexes[cdidx]);
    if (colorMap_.size() > kMaxMcuSize)
        throw ConfigError("neopixel chain too long");

    // Initialize color data
    colorData_.assign(colorMap_.size(), 0);
    updateColorData(helper_.state());
    oldColorData_.resize(colorData_.size());
    for (size_t i = 0; i < colorData_.size(); ++i)
        oldColorData_[i] = static_cast<uint8_t>(colorData_[i] ^ 1);

    // Register callbacks — upstream klippy:connect -> send_data,
    // deferred until the MCU config commands exist.
    afterMcuConfigured(*mcu_, *printer,
                       [this]() { sendData(std::nullopt); });
}

void PrinterNeopixel::buildConfig()
{
    const int64_t bmt = mcu_->secondsToClock(kBitMaxTime);
    const int64_t rmt = mcu_->secondsToClock(kResetMinTime);
    mcu_->addConfigCmd(std::format(
        "config_neopixel oid={} pin={} data_size={} bit_max_ticks={}"
        " reset_min_ticks={}",
        oid_, pin_, colorData_.size(), bmt, rmt));
    const auto cmdQueue = mcu_->allocCommandQueue();
    neopixelUpdateCmd_ = mcu_->lookupCommand(
        "neopixel_update oid=%c pos=%hu data=%*s", cmdQueue);
    neopixelSendCmd_ = mcu_->lookupQueryCommand(
        "neopixel_send oid=%c", "neopixel_result oid=%c success=%c",
        static_cast<uint8_t>(oid_), cmdQueue);
}

StatusMap PrinterNeopixel::getStatus(double eventtime)
{
    (void)eventtime;
    return helper_.getStatus();
}

void PrinterNeopixel::updateColorData(const LedHelper::LedState& ledState)
{
    for (size_t cdidx = 0; cdidx < colorMap_.size(); ++cdidx) {
        const auto [lidx, cidx] = colorMap_[cdidx];
        colorData_[cdidx] =
            byteFromUnit(ledState[lidx].at(cidx));
    }
}

void PrinterNeopixel::updateLeds(const LedHelper::LedState& ledState,
                                 std::optional<double> printTime)
{
    updateColorData(ledState);
    sendData(printTime);
}

void PrinterNeopixel::sendData(std::optional<double> printTime)
{
    if (colorData_ == oldColorData_)
        return;
    if (sendInFlight_) {
        // Upstream blocks here; the in-flight loop re-checks the
        // framebuffer and picks this change up on its next round.
        pendingTimes_.push_back(printTime);
        return;
    }
    sendTask_ = sendDataTask(printTime);
}

Task<void> PrinterNeopixel::sendDataTask(std::optional<double> printTime)
{
    sendInFlight_ = true;
    try {
        if (!neopixelUpdateCmd_.has_value() ||
            !neopixelSendCmd_.has_value()) {
            // Upstream would AttributeError on the None command
            // wrappers (pre-config transmit edge); log and drop.
            throw McuCommandError(
                "neopixel commands not yet configured");
        }
        for (;;) {
            if (colorData_ == oldColorData_)
                break;

            // Find the position of all changed bytes in this framebuffer
            struct Diff {
                int pos;
                int count;
            };
            std::vector<Diff> diffs;
            for (size_t i = 0; i < colorData_.size(); ++i) {
                if (colorData_[i] != oldColorData_[i])
                    diffs.push_back({static_cast<int>(i), 1});
            }
            // Batch together changes that are close to each other
            for (int i = static_cast<int>(diffs.size()) - 2; i >= 0;
                 --i) {
                const int pos = diffs[i].pos;
                const int npos = diffs[i + 1].pos;
                const int ncount = diffs[i + 1].count;
                if (pos + 5 >= npos && ncount < 16) {
                    diffs[i].count = ncount + (npos - pos);
                    diffs.erase(diffs.begin() + i + 1);
                }
            }
            // Transmit changes
            for (const auto& d : diffs) {
                const std::vector<uint8_t> chunk(
                    colorData_.begin() + d.pos,
                    colorData_.begin() + d.pos + d.count);
                neopixelUpdateCmd_->send({pi(oid_), pi(d.pos), pb(chunk)},
                                         0, kBackgroundPriorityClock);
            }
            oldColorData_ = colorData_;

            // Instruct mcu to update the LEDs
            int64_t minclock = 0;
            if (printTime.has_value())
                minclock = mcu_->printTimeToClock(*printTime);
            if (!getPrinter()->startArgs().debugoutput.has_value()) {
                bool success = false;
                // GCC 11 ICEs when an initializer_list of class-type
                // elements is materialized inside a co_await expression
                // — hoist it out.
                const std::vector<protocol::ParamValue> args{pi(oid_)};
                for (int i = 0; i < 8 && !success; ++i) {
                    const ResponseParams params =
                        co_await neopixelSendCmd_->send(
                            args, minclock, kBackgroundPriorityClock);
                    success = paramTruthy(params, "success");
                }
                if (!success)
                    getPrinter()->log(
                        "Neopixel update did not succeed");
            }

            // Pick up the print time of the next queued send_data call
            // (upstream would run it serially after this one returns).
            if (pendingTimes_.empty()) {
                printTime = std::nullopt;
            } else {
                printTime = pendingTimes_.front();
                pendingTimes_.pop_front();
            }
        }
    } catch (const std::exception& e) {
        getPrinter()->log(std::string("neopixel send_data error: ") +
                          e.what());
    }
    sendInFlight_ = false;
    // Any leftover pending times correspond to changes already covered
    // by the final diff round (upstream's blocked calls would early
    // return on new_data == old_data).
    pendingTimes_.clear();
    co_return;
}

// ---------------------------------------------------------------------------
// dotstar.py — PrinterDotstar ([dotstar <name>])
// ---------------------------------------------------------------------------

PrinterDotstar::PrinterDotstar(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , chainCount_(static_cast<size_t>(
          config.getIntOr("chain_count", 1, 1).value_or(1)))
    , helper_(config,
              [this](const LedHelper::LedState& s,
                     std::optional<double> pt) { updateLeds(s, pt); },
              chainCount_)
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);

    // Configure a software spi bus
    const PinParams dataPinParams =
        ppins.lookupPin(config.get("data_pin"));
    const PinParams clockPinParams =
        ppins.lookupPin(config.get("clock_pin"));
    if (dataPinParams.chip != clockPinParams.chip)
        throw ConfigError("Dotstar pins must be on same mcu");
    mcu_ = dynamic_cast<Mcu*>(dataPinParams.chip);
    if (mcu_ == nullptr)
        throw ConfigError("Dotstar pins must be on an mcu");
    // Upstream: sw_spi_pins = (data, data, clock) — the data pin serves
    // as both miso and mosi.
    const std::array<std::string, 3> swPins{dataPinParams.pin,
                                            dataPinParams.pin,
                                            clockPinParams.pin};
    spiObj_ = std::make_shared<McuSpi>(*mcu_, std::nullopt,
                                       std::nullopt, 0, 500000, swPins);

    // Register commands — upstream klippy:connect -> handle_connect,
    // deferred until the MCU config commands exist.
    afterMcuConfigured(*mcu_, *printer,
                       [this]() { handleConnect(); });
}

StatusMap PrinterDotstar::getStatus(double eventtime)
{
    (void)eventtime;
    return helper_.getStatus();
}

void PrinterDotstar::handleConnect()
{
    updateLeds(helper_.state(), std::nullopt);
}

void PrinterDotstar::updateLeds(const LedHelper::LedState& ledState,
                                std::optional<double> printTime)
{
    if (prevData_.has_value() && *prevData_ == ledState)
        return;
    prevData_ = ledState;

    // Build data to send
    std::vector<uint8_t> data((ledState.size() + 2) * 4, 0);
    for (size_t i = 0; i < ledState.size(); ++i) {
        const auto& color = ledState[i];
        // Upstream unpacks (red, green, blue, white) — exactly 4.
        if (color.size() != 4)
            throw CommandError(
                "dotstar led color must have 4 components");
        const size_t idx = (i + 1) * 4;
        data[idx] = 0xff;
        data[idx + 1] = byteFromUnit(color[2]); // blue
        data[idx + 2] = byteFromUnit(color[1]); // green
        data[idx + 3] = byteFromUnit(color[0]); // red
    }
    for (size_t i = data.size() - 4; i < data.size(); ++i)
        data[i] = 0xff;

    // Transmit update
    int64_t minclock = 0;
    if (printTime.has_value())
        minclock = mcu_->printTimeToClock(*printTime);
    for (size_t off = 0; off < data.size(); off += 20) {
        const size_t n = std::min<size_t>(20, data.size() - off);
        spiObj_->spiSend(
            std::vector<uint8_t>(data.begin() + off,
                                 data.begin() + off + n),
            minclock, kBackgroundPriorityClock);
    }
}

// ---------------------------------------------------------------------------
// pca9533.py — PCA9533 ([pca9533 <name>])
// ---------------------------------------------------------------------------

namespace {
/// Upstream PCA9533 register addresses.
constexpr uint8_t kPca9533Pwm0 = 0b010;
constexpr uint8_t kPca9533Pwm1 = 0b100;
constexpr uint8_t kPca9533Pls0 = 0b101;
} // namespace

Pca9533::Pca9533(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , helper_(config,
              [this](const LedHelper::LedState& s,
                     std::optional<double> pt) { updateLeds(s, pt); },
              1)
{
    Printer* printer = config.getPrinter();
    // Upstream: bus.MCU_I2C_from_config(config, default_addr=98)
    i2c_ = mcuI2cFromConfig(config, 98);
    afterMcuConfigured(i2c_->getMcu(), *printer,
                       [this]() { handleConnect(); });
}

StatusMap Pca9533::getStatus(double eventtime)
{
    (void)eventtime;
    return helper_.getStatus();
}

void Pca9533::handleConnect()
{
    i2c_->i2cWrite({kPca9533Pwm0, 85});
    i2c_->i2cWrite({kPca9533Pwm1, 170});
    updateLeds(helper_.state(), std::nullopt);
}

void Pca9533::updateLeds(const LedHelper::LedState& ledState,
                         std::optional<double> printTime)
{
    static const int rmap[5] = {0, 2, 3, 1, 1};
    const auto& color = ledState[0];
    // Upstream unpacks red, green, blue, white = led_state[0] — exactly 4.
    if (color.size() != 4)
        throw CommandError("pca9533 led color must have 4 components");
    const int mapped[4] = {
        rmap[static_cast<int>(color[0] * 4.)],
        rmap[static_cast<int>(color[1] * 4.)],
        rmap[static_cast<int>(color[2] * 4.)],
        rmap[static_cast<int>(color[3] * 4.)],
    };
    const int red = mapped[0], green = mapped[1], blue = mapped[2],
              white = mapped[3];
    const uint8_t ls0 = static_cast<uint8_t>(
        (white << 6) | (blue << 4) | (green << 2) | red);
    int64_t minclock = 0;
    if (printTime.has_value())
        minclock = i2c_->getMcu().printTimeToClock(*printTime);
    i2c_->i2cWrite({kPca9533Pls0, ls0}, minclock,
                   kBackgroundPriorityClock);
}

// ---------------------------------------------------------------------------
// pca9632.py — PCA9632 ([pca9632 <name>])
// ---------------------------------------------------------------------------

namespace {
/// Upstream PCA9632 register addresses.
constexpr uint8_t kPca9632Mode1 = 0x00;
constexpr uint8_t kPca9632Mode2 = 0x01;
constexpr uint8_t kPca9632Pwm0 = 0x02;
constexpr uint8_t kPca9632Ledout = 0x08;
constexpr int kLedPwm = 0x02;
} // namespace

Pca9632::Pca9632(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , helper_(config,
              [this](const LedHelper::LedState& s,
                     std::optional<double> pt) { updateLeds(s, pt); },
              1)
{
    Printer* printer = config.getPrinter();
    // Upstream: bus.MCU_I2C_from_config(config, default_addr=98)
    i2c_ = mcuI2cFromConfig(config, 98);

    const std::string colorOrder =
        config.getOr("color_order", std::optional<std::string>("RGBW"))
            .value_or("RGBW");
    std::string sorted = colorOrder;
    std::sort(sorted.begin(), sorted.end());
    if (sorted != "BGRW")
        throw ConfigError("Invalid color_order '" + colorOrder + "'");
    // Upstream: color_map = ["RGBW".index(c) for c in color_order]
    for (char c : colorOrder) {
        const size_t idx = std::string("RGBW").find(c);
        colorMap_.push_back(static_cast<int>(idx));
    }

    afterMcuConfigured(i2c_->getMcu(), *printer,
                       [this]() { handleConnect(); });
}

StatusMap Pca9632::getStatus(double eventtime)
{
    (void)eventtime;
    return helper_.getStatus();
}

void Pca9632::regWrite(int reg, int val, int64_t minClock)
{
    const auto it = prevRegs_.find(reg);
    if (it != prevRegs_.end() && it->second == val)
        return;
    prevRegs_[reg] = val;
    i2c_->i2cWrite({static_cast<uint8_t>(reg),
                    static_cast<uint8_t>(val)},
                   minClock, kBackgroundPriorityClock);
}

void Pca9632::handleConnect()
{
    // Configure MODE1
    regWrite(kPca9632Mode1, 0x00);
    // Configure MODE2 (DIMMING, INVERT, CHANGE ON STOP,TOTEM)
    regWrite(kPca9632Mode2, 0x15);

    updateLeds(helper_.state(), std::nullopt);
}

void Pca9632::updateLeds(const LedHelper::LedState& ledState,
                         std::optional<double> printTime)
{
    int64_t minclock = 0;
    if (printTime.has_value())
        minclock = i2c_->getMcu().printTimeToClock(*printTime);

    const auto& color = ledState[0];
    int chan[4];
    for (int k = 0; k < 4; ++k)
        chan[k] = static_cast<int>(color[colorMap_[k]] * 255. + .5);
    for (int k = 0; k < 4; ++k)
        regWrite(kPca9632Pwm0 + k, chan[k], minclock);

    int ledout = 0;
    for (int k = 0; k < 4; ++k) {
        if (chan[k] != 0)
            ledout |= kLedPwm << (k * 2);
    }
    regWrite(kPca9632Ledout, ledout, minclock);
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

void registerLedModules(ModuleRegistry& registry)
{
    // led.load_config_prefix — [led <name>] PWM-driven RGB(W) LED.
    registry.registerModule(
        "led", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterPwmLed>(config);
        });

    // neopixel.load_config_prefix — [neopixel <name>].
    registry.registerModule(
        "neopixel", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterNeopixel>(config);
        });

    // dotstar.load_config_prefix — [dotstar <name>].
    registry.registerModule(
        "dotstar", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterDotstar>(config);
        });

    // pca9533.load_config_prefix — [pca9533 <name>].
    registry.registerModule(
        "pca9533", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<Pca9533>(config);
        });

    // pca9632.load_config_prefix — [pca9632 <name>].
    registry.registerModule(
        "pca9632", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<Pca9632>(config);
        });
}

} // namespace tether::klipper::host

