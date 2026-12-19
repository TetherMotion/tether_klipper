#pragma once

/**
 * @file Buttons.hpp
 * @brief Master 'buttons' printer object — port of klippy/extras/buttons.py
 * (KLIPPY-064, needed by the filament sensor modules): MCU_buttons serial
 * protocol, MCU_ADC_buttons, DebounceButton, rotary encoders, and the
 * PrinterButtons registry object.
 *
 * Upstream query_adc is required at construction (ADC button support);
 * rotary-encoder state tables are ported verbatim.
 */

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/McuAdc.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;
class McuCommand;
class Printer;
class PrinterPins;
class QueryADC;
class AsyncResponseHandle;

/// Upstream button callback signature: (eventtime, state).
/// `state` is the (possibly multi-bit) debounced button value.
using ButtonCallback = std::function<void(double eventtime, int state)>;
/// Upstream rotary-encoder step callbacks take only eventtime.
using RotaryStepCallback = std::function<void(double eventtime)>;
/// Upstream *_button_push user callbacks also take only eventtime
/// (register_button_push / register_adc_button_push wrap them).
using ButtonPushCallback = std::function<void(double eventtime)>;

/**
 * @brief Abstract 'buttons' printer object — the duck-typed interface
 * filament sensors (and later gcode_button/menu modules) consume.
 * Implemented by PrinterButtons; tests may substitute a fake.
 */
class Buttons : public PrinterObject {
public:
    explicit Buttons(Printer* printer = nullptr) : PrinterObject(printer) {}

    /// Upstream register_debounce_button(pin, callback, config).
    virtual void registerDebounceButton(const std::string& pin,
                                        ButtonCallback callback,
                                        ConfigWrapper& config) = 0;
    /// Upstream register_buttons(pins, callback).
    virtual void registerButtons(const std::vector<std::string>& pins,
                                 ButtonCallback callback) = 0;
    /// Upstream register_button_push(pin, callback) — callback takes
    /// only eventtime (upstream helper fires it on state transitions).
    virtual void registerButtonPush(const std::string& pin,
                                    ButtonPushCallback callback) = 0;
    /// Upstream register_debounce_adc_button(pin, min, max, pullup, cb, cfg).
    virtual void registerDebounceAdcButton(const std::string& pin,
                                           double minVal, double maxVal,
                                           double pullup,
                                           ButtonCallback callback,
                                           ConfigWrapper& config) = 0;
    /// Upstream register_adc_button(pin, min, max, pullup, callback).
    virtual void registerAdcButton(const std::string& pin, double minVal,
                                   double maxVal, double pullup,
                                   ButtonCallback callback) = 0;
    /// Upstream register_adc_button_push(pin, min, max, pullup, callback)
    /// — callback takes only eventtime.
    virtual void registerAdcButtonPush(const std::string& pin, double minVal,
                                       double maxVal, double pullup,
                                       ButtonPushCallback callback) = 0;
    /// Upstream register_rotary_encoder(pin1, pin2, cw, ccw, steps_per_detent).
    virtual void registerRotaryEncoder(const std::string& pin1,
                                       const std::string& pin2,
                                       RotaryStepCallback cwCallback,
                                       RotaryStepCallback ccwCallback,
                                       int stepsPerDetent) = 0;
};

/**
 * @brief Upstream DebounceButton — trailing-edge debounce with
 * 'debounce_delay' seconds from the module config section.
 */
class DebounceButton {
public:
    DebounceButton(ConfigWrapper& config, ButtonCallback buttonAction);

    /// Upstream button_handler(eventtime, state).
    void buttonHandler(double eventtime, int state);

private:
    /// Upstream _debounce_event.
    void debounceEvent(double eventtime);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    ButtonCallback buttonAction_;
    double debounceDelay_ = 0.;
    std::optional<int> logicalState_;
    std::optional<int> physicalState_;
    std::optional<double> latestEventtime_;
    TimerHandle debounceTimer_;
};

/**
 * @brief Upstream MCU_buttons — one MCU button bank (<= 8 pins) driven by
 * the firmware buttons_query/buttons_state protocol.
 */
class McuButtons : public PrinterObject {
public:
    explicit McuButtons(Mcu& mcu);

    /// Upstream setup_buttons(pin_params_list, callback).
    void setupButtons(const std::vector<PinParams>& pinParams,
                      ButtonCallback callback);

    /// Upstream handle_buttons_state (serial response callback; public so
    /// tests can inject state without a live MCU link).
    void handleButtonsState(const ResponseParams& params);

    int pinCount() const { return static_cast<int>(pinList_.size()); }

private:
    /// Upstream _build_config (registered as MCU config callback).
    void buildConfig();

    struct PinInfo {
        std::string pin;
        int pullup = 0;
    };
    struct CallbackEntry {
        uint32_t mask = 0;
        int shift = 0;
        ButtonCallback callback;
    };

    Mcu& mcu_;
    std::vector<PinInfo> pinList_;
    std::vector<CallbackEntry> callbacks_;
    uint32_t invert_ = 0;
    int lastButton_ = 0;
    int ackCount_ = 0;
    int oid_ = -1;
    uint32_t cmdQueue_ = 0;
    std::optional<McuCommand> ackCmd_;
    std::shared_ptr<AsyncResponseHandle> responseHandle_;
};

/**
 * @brief Upstream MCU_ADC_buttons — ADC-sampled button bank with
 * resistor-ladder value windows and time debounce.
 */
class McuAdcButtons {
public:
    McuAdcButtons(Printer& printer, const std::string& pin, double pullup);

    /// Upstream setup_button(min_value, max_value, callback).
    void setupButton(double minValue, double maxValue,
                     ButtonCallback callback);

    /// Upstream adc_callback(samples) — public for tests.
    void adcCallback(const std::vector<AdcSample>& samples);

private:
    /// Upstream call_button.
    void callButton(int button, bool state);

    Reactor* reactor_ = nullptr;
    std::deque<std::tuple<double, double, ButtonCallback>> buttons_;
    std::optional<int> lastButton_;
    std::optional<int> lastPressed_;
    double lastDebounceTime_ = 0.;
    double pullup_ = 0.;
    double minValue_ = 999999999999.9;
    double maxValue_ = 0.;
    AdcPin* mcuAdc_ = nullptr;
    /// Keeps the ADC pin object alive (upstream holds a Python ref).
    std::shared_ptr<PrinterObject> adcObj_;
};

/// Upstream BaseRotaryEncoder + Full/HalfStepRotaryEncoder tables.
class RotaryEncoder {
public:
    RotaryEncoder(RotaryStepCallback cwCallback,
                  RotaryStepCallback ccwCallback, bool halfStep);
    /// Upstream encoder_callback(eventtime, state).
    void encoderCallback(double eventtime, int state);

private:
    static constexpr int kRStart = 0x0;
    static constexpr int kRDirCw = 0x10;
    static constexpr int kRDirCcw = 0x20;
    static constexpr int kRDirMsk = 0x30;

    RotaryStepCallback cwCallback_;
    RotaryStepCallback ccwCallback_;
    bool halfStep_ = false;
    int encoderState_ = kRStart;
};

/**
 * @brief Upstream PrinterButtons — the 'buttons' printer object.
 */
class PrinterButtons : public Buttons {
public:
    explicit PrinterButtons(ConfigWrapper& config);

    void registerDebounceButton(const std::string& pin,
                                ButtonCallback callback,
                                ConfigWrapper& config) override;
    void registerButtons(const std::vector<std::string>& pins,
                         ButtonCallback callback) override;
    void registerButtonPush(const std::string& pin,
                            ButtonPushCallback callback) override;
    void registerDebounceAdcButton(const std::string& pin, double minVal,
                                   double maxVal, double pullup,
                                   ButtonCallback callback,
                                   ConfigWrapper& config) override;
    void registerAdcButton(const std::string& pin, double minVal,
                           double maxVal, double pullup,
                           ButtonCallback callback) override;
    void registerAdcButtonPush(const std::string& pin, double minVal,
                               double maxVal, double pullup,
                               ButtonPushCallback callback) override;
    void registerRotaryEncoder(const std::string& pin1,
                               const std::string& pin2,
                               RotaryStepCallback cwCallback,
                               RotaryStepCallback ccwCallback,
                               int stepsPerDetent) override;

private:
    /// Upstream register_adc_button.
    void registerAdcButtonImpl(const std::string& pin, double minVal,
                               double maxVal, double pullup,
                               ButtonCallback callback);

    Printer* printer_ = nullptr;
    PrinterPins* ppins_ = nullptr;
    QueryADC* queryAdc_ = nullptr;

    /// Owns every DebounceButton / RotaryEncoder / McuAdcButtons so the
    /// stored callbacks stay valid for the object's lifetime.
    std::deque<std::unique_ptr<DebounceButton>> debounceButtons_;
    std::deque<std::unique_ptr<RotaryEncoder>> rotaryEncoders_;
    std::deque<std::unique_ptr<McuAdcButtons>> adcButtonsStore_;
    std::deque<std::unique_ptr<McuButtons>> mcuButtonsStore_;
    /// Upstream self.mcu_buttons / self.adc_buttons maps.
    std::unordered_map<std::string, McuButtons*> mcuButtons_;
    std::unordered_map<std::string, McuAdcButtons*> adcButtons_;
};

/// Upstream buttons.load_config — register the 'buttons' module.
void registerButtonsModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
