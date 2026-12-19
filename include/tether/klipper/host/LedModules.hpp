#pragma once

/**
 * @file LedModules.hpp
 * @brief Master port of the upstream LED modules (KLIPPY-066), pinned
 *        Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb:
 *
 *  - klippy/extras/led.py       — LEDHelper + PrinterPWMLED ([led <name>])
 *  - klippy/extras/neopixel.py  — PrinterNeoPixel   ([neopixel <name>])
 *  - klippy/extras/dotstar.py   — PrinterDotstar    ([dotstar <name>])
 *  - klippy/extras/pca9533.py   — PCA9533           ([pca9533 <name>])
 *  - klippy/extras/pca9632.py   — PCA9632           ([pca9632 <name>])
 *
 * All five are upstream load_config_prefix modules.  LEDHelper is the
 * shared color state / SET_LED / SET_LED_TEMPLATE / template-evaluator
 * machinery ported from led.py; each driver module supplies an
 * update_leds(led_state, print_time) transmit callback.
 */

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Mcu;
class ModuleRegistry;
class PrinterTemplateEvaluator;

///
/// Upstream led.LEDHelper — per-module LED color state, initial_* config
/// options, template evaluation, and the SET_LED / SET_LED_TEMPLATE mux
/// commands.  The update callback matches upstream update_func(led_state,
/// print_time); print_time is std::nullopt for upstream None.
///
class LedHelper {
public:
    /// One LED color: upstream 4-tuple (red, green, blue, white); a
    /// display template may produce a 5-element tuple upstream, so the
    /// port keeps a variable-length vector.
    using Color = std::vector<double>;
    /// Upstream led_state: one Color per LED in the chain.
    using LedState = std::vector<Color>;
    /// Upstream update_func(led_state, print_time).
    using UpdateFunc =
        std::function<void(const LedState&, std::optional<double>)>;

    LedHelper(ConfigWrapper& config, UpdateFunc updateFunc,
              size_t ledCount);

    size_t ledCount() const { return ledCount_; }
    const LedState& state() const { return ledState_; }
    /// Upstream get_status()['color_data'].
    StatusMap getStatus() const;
    /// Upstream _set_color(index, color); index is 1-based, nullopt sets
    /// every LED (upstream index=None).
    void setColor(std::optional<size_t> index, const Color& color);
    /// Upstream _template_update(index, text); index is 1-based.
    void templateUpdate(size_t index, const std::string& text);
    /// Upstream _check_transmit(print_time=None).
    void checkTransmit(std::optional<double> printTime = std::nullopt);

private:
    void cmdSetLed(GcodeCommand& gcmd);
    void cmdSetLedTemplate(GcodeCommand& gcmd);

    Printer* printer_ = nullptr;
    UpdateFunc updateFunc_;
    LedState ledState_;
    std::atomic<bool> needTransmit_{false};
    size_t ledCount_ = 1;
    std::string ledName_; ///< config.get_name().split()[-1]
    std::shared_ptr<PrinterTemplateEvaluator> templateEval_;
    /// Per-LED template callbacks; deque storage keeps element addresses
    /// stable so &tcallbacks_[i] is a valid PrinterTemplateEvaluator
    /// owner key (upstream keys active_templates by the callback object).
    std::deque<std::function<void(const std::string&)>> tcallbacks_;
};

///
/// Upstream led.PrinterPWMLED — [led <name>], PWM-driven RGB(W) LED.
///
class PrinterPwmLed : public PrinterObject {
public:
    explicit PrinterPwmLed(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream update_leds(led_state, print_time).
    void updateLeds(const LedHelper::LedState& ledState,
                    std::optional<double> printTime);

    struct ChannelPin {
        int channel = 0; ///< 0=red 1=green 2=blue 3=white
        std::shared_ptr<IPin> pin;
    };

    std::vector<ChannelPin> pins_;
    LedHelper::Color prevColor_;
    double lastPrintTime_ = 0.;
    LedHelper helper_;
};

///
/// Upstream neopixel.PrinterNeoPixel — [neopixel <name>].
///
class PrinterNeopixel : public PrinterObject {
public:
    explicit PrinterNeopixel(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream build_config (registered as MCU config callback).
    void buildConfig();
    /// Upstream update_color_data.
    void updateColorData(const LedHelper::LedState& ledState);
    /// Upstream update_leds(led_state, print_time).
    void updateLeds(const LedHelper::LedState& ledState,
                    std::optional<double> printTime);
    /// Upstream send_data(print_time=None) — entry point; serializes
    /// in-flight transmissions like upstream's blocking send.
    void sendData(std::optional<double> printTime);
    /// Coroutine form of upstream send_data (the neopixel_send query
    /// round-trip suspends the reactor coroutine instead of blocking).
    Task<void> sendDataTask(std::optional<double> printTime);

    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    std::string pin_;
    size_t chainCount_ = 1;
    /// color_map: framebuffer byte index -> (led index, "RGBW" channel).
    std::vector<std::pair<int, int>> colorMap_;
    std::vector<uint8_t> colorData_;
    std::vector<uint8_t> oldColorData_;
    LedHelper helper_;
    std::optional<McuCommand> neopixelUpdateCmd_;
    std::optional<McuQueryCommand> neopixelSendCmd_;
    Task<void> sendTask_;
    bool sendInFlight_ = false;
    /// Print times of send_data calls that arrived mid-transmission
    /// (upstream blocks and would run them serially afterwards).
    std::deque<std::optional<double>> pendingTimes_;
};

///
/// Upstream dotstar.PrinterDotstar — [dotstar <name>] (software SPI).
///
class PrinterDotstar : public PrinterObject {
public:
    explicit PrinterDotstar(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream handle_connect (klippy:connect).
    void handleConnect();
    /// Upstream update_leds(led_state, print_time).
    void updateLeds(const LedHelper::LedState& ledState,
                    std::optional<double> printTime);

    size_t chainCount_ = 1;
    std::optional<LedHelper::LedState> prevData_;
    LedHelper helper_;
    std::shared_ptr<McuSpi> spiObj_;
    Mcu* mcu_ = nullptr;
};

///
/// Upstream pca9533.PCA9533 — [pca9533 <name>] I2C LED driver.
///
class Pca9533 : public PrinterObject {
public:
    explicit Pca9533(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream handle_connect (klippy:connect).
    void handleConnect();
    /// Upstream update_leds(led_state, print_time).
    void updateLeds(const LedHelper::LedState& ledState,
                    std::optional<double> printTime);

    LedHelper helper_;
    std::shared_ptr<McuI2c> i2c_;
};

///
/// Upstream pca9632.PCA9632 — [pca9632 <name>] I2C LED driver.
///
class Pca9632 : public PrinterObject {
public:
    explicit Pca9632(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream handle_connect (klippy:connect).
    void handleConnect();
    /// Upstream reg_write(reg, val, minclock=0).
    void regWrite(int reg, int val, int64_t minClock = 0);
    /// Upstream update_leds(led_state, print_time).
    void updateLeds(const LedHelper::LedState& ledState,
                    std::optional<double> printTime);

    /// color_map: PWM channel -> "RGBW" source index.
    std::vector<int> colorMap_;
    std::map<int, int> prevRegs_;
    LedHelper helper_;
    std::shared_ptr<McuI2c> i2c_;
};

/// Registers the KLIPPY-066 LED modules: led, neopixel, dotstar,
/// pca9533, pca9632 (all upstream load_config_prefix modules).
void registerLedModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
