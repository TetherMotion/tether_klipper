#pragma once

/**
 * @file OutputPin.hpp
 * @brief Master port of the shared support machinery of upstream
 *        klippy/extras/output_pin.py (pinned Klipper commit ce7002b):
 *        GCodeRequestQueue (motion-queue-aware deferred pin updates) and
 *        PrinterTemplateEvaluator (display_template-driven fan/output
 *        control via SET_* TEMPLATE= parameters).
 *
 * The [output_pin <name>] module itself is a later phase (KLIPPY plan
 * 20.4); these classes are the pieces fan.py/fan_generic.py consume.
 */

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
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::motion {
class MotionQueuing;
class SyncEmitter;
}

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class Mcu;
class Printer;
class PrinterGCodeMacro;
class ToolHead;

/**
 * @brief Upstream output_pin.GCodeRequestQueue.
 *
 * Defers pin updates through the motion queue's flush notifications so
 * PWM/digital changes land at print-times consistent with queued moves.
 * The apply callback returns either nothing (normal) or
 * {"discard"|"reschedule"|"repeat", next_min_time} like upstream.
 */
class GCodeRequestQueue {
public:
    /// cb(print_time, value) -> optional<action, next_min_flush_time>.
    using ApplyCallback =
        std::function<std::optional<std::pair<std::string, double>>(
            double printTime, double value)>;

    GCodeRequestQueue(ConfigWrapper& config, Mcu& mcu,
                      ApplyCallback callback);

    /// Upstream queue_gcode_request — schedule at the next lookahead
    /// move's print time.
    void queueGcodeRequest(double value);
    /// Upstream send_async_request — apply ASAP at an estimated
    /// print time (or the given print_time).
    void sendAsyncRequest(double value,
                          std::optional<double> printTime = std::nullopt);

private:
    void handleConnect();
    void flushNotification(double mustFlushTime, double maxStepGenTime);
    void queueRequest(double printTime, double value);

    Printer* printer_ = nullptr;
    Mcu* mcu_ = nullptr;
    tether::klipper::motion::MotionQueuing* motionQueuing_ = nullptr;
    ApplyCallback callback_;
    std::deque<std::pair<double, double>> rqueue_;
    double nextMinFlushTime_ = 0.;
    size_t flushCallbackId_ = 0;
};

/**
 * @brief Upstream output_pin.PrinterTemplateEvaluator — registered as
 *        the 'template_evaluator' printer object.  Renders
 *        [display_template] sections every RENDER_TIME (0.5s) and
 *        delivers the text to each registered callback.
 */
class PrinterTemplateEvaluator : public PrinterObject {
public:
    /// cb(rendered_text) — upstream _template_update signature.
    using TemplateCallback = std::function<void(const std::string& text)>;
    /// Optional post-render flush hook (upstream flush_callback).
    using FlushCallback = std::function<void()>;

    explicit PrinterTemplateEvaluator(ConfigWrapper& config);

    /**
     * @brief Upstream set_template(gcmd, callback, flush_callback=None).
     * @param owner Stable per-consumer key (upstream keys by the bound
     *        callback; one active template per consumer).  Pass the
     *        owning module's `this`.
     * An empty TEMPLATE value removes the owner's active template
     * (upstream template=None branch).
     */
    void setTemplate(const void* owner, const GcodeCommand& gcmd,
                     TemplateCallback callback,
                     FlushCallback flushCallback = {});

private:
    void activateTimer();
    /// Upstream _render; returns the next waketime.
    double render(double eventtime);

    struct ActiveTemplate {
        /// Cache key: template identity + sorted params (upstream uid).
        std::string cacheKey;
        std::string templateName;   ///< jinja template name
        std::map<std::string, StatusValue> params; ///< param_* values
        TemplateCallback callback;
        FlushCallback flushCallback;
    };

    Printer* printer_ = nullptr;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    /// display_template printer object (upstream display_templates).
    class PrinterDisplayTemplates* displayTemplates_ = nullptr;
    /// owner key -> active template (upstream active_templates).
    std::map<const void*, ActiveTemplate> activeTemplates_;
    TimerHandle renderTimer_;
};

/// Upstream output_pin.lookup_template_eval: lazily create the
/// 'template_evaluator' printer object.
std::shared_ptr<PrinterTemplateEvaluator>
lookupTemplateEvaluator(ConfigWrapper& config);

// ---------------------------------------------------------------------------
// KLIPPY-045 — output pin / servo / pwm_tool / pwm_cycle_time /
// static_digital_output / static_pwm_clock / multi_pin modules
// (upstream klippy/extras/{output_pin,servo,pwm_tool,pwm_cycle_time,
// static_digital_output,static_pwm_clock,multi_pin}.py @ ce7002b).
// ---------------------------------------------------------------------------

class GcodeCommand;
class ModuleRegistry;

/// Upstream output_pin.PrinterOutputPin — [output_pin <name>].
class PrinterOutputPin : public PrinterObject {
public:
    explicit PrinterOutputPin(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream _set_pin — GCodeRequestQueue apply callback.
    std::optional<std::pair<std::string, double>> setPin(double printTime,
                                                       double value);
    /// Upstream _template_update.
    void templateUpdate(const std::string& text);
    void cmdSetPin(GcodeCommand& gcmd);

    bool isPwm_ = false;
    double scale_ = 1.;
    double lastValue_ = 0.;
    std::shared_ptr<IPin> mcuPin_;
    std::unique_ptr<GCodeRequestQueue> gcrq_;
    std::shared_ptr<PrinterTemplateEvaluator> templateEval_;
};

/// Upstream servo.PrinterServo — [servo <name>].
class PrinterServo : public PrinterObject {
public:
    explicit PrinterServo(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream _set_pwm — GCodeRequestQueue apply callback.
    std::optional<std::pair<std::string, double>> setPwm(double printTime,
                                                       double value);
    /// Upstream _get_pwm_from_angle.
    double getPwmFromAngle(double angle) const;
    /// Upstream _get_pwm_from_pulse_width.
    double getPwmFromPulseWidth(double width) const;
    void cmdSetServo(GcodeCommand& gcmd);

    double minWidth_ = 0., maxWidth_ = 0.;
    double maxAngle_ = 0., angleToWidth_ = 0., widthToValue_ = 0.;
    double lastValue_ = 0.;
    std::shared_ptr<IPin> mcuServo_;
    std::unique_ptr<GCodeRequestQueue> gcrq_;
};

/**
 * @brief Upstream pwm_tool.MCU_queued_pwm — host-side queued PWM pin.
 * Unlike MCUPwm this injects updates through the motion-queuing
 * SyncEmitter so they interleave with step generation in the MCU move
 * queue, and resends periodic updates while a non-default value is
 * active (maximum_mcu_duration expiry tracking).
 */
class MCUQueuedPwm : public PrinterObject, public IPin {
public:
    MCUQueuedPwm(ConfigWrapper& config, const PinParams& pinParams);

    Mcu* getMcu() override { return &mcu_; }
    void setupMaxDuration(double maxDuration) override
    {
        maxDuration_ = maxDuration;
    }
    void setupCycleTime(double cycleTime, bool hardwarePwm) override;
    void setupStartValue(double startValue,
                         double shutdownValue) override;
    void setPwm(double printTime, double value) override;
    void setDigital(double, double) override
    {
        throw PinError("pin does not support digital output");
    }

    // -- Test/inspection ---------------------------------------------------
    double cycleTime() const { return cycleTime_; }
    double maxDuration() const { return maxDuration_; }
    bool hardwarePwm() const { return hardwarePwm_; }
    double lastValue() const { return lastValue_; }

private:
    /// Upstream _build_config (registered as config callback).
    void buildConfig();
    /// Upstream _send_update.
    void sendUpdate(int64_t clock, int32_t val);
    /// Upstream _gen_intermediate_updates.
    void genIntermediateUpdates(int64_t clock);
    /// Upstream _flush_notification.
    void flushNotification(double mustFlushTime, double maxStepGenTime);

    Mcu& mcu_;
    motion::MotionQueuing* motionQueuing_ = nullptr;
    motion::SyncEmitter* syncemitter_ = nullptr;
    size_t flushCallbackId_ = 0;
    bool hardwarePwm_ = false;
    double cycleTime_ = 0.100;
    double maxDuration_ = 2.;
    std::optional<int> oid_;
    std::string pin_;
    int invert_ = 0;
    double startValue_ = 0., shutdownValue_ = 0.;
    int64_t lastClock_ = 0;
    double lastValue_ = 0., defaultValue_ = 0.;
    int64_t durationTicks_ = 0;
    double pwmMax_ = 0.;
    uint32_t setCmdTag_ = 0;
};

/// Upstream pwm_tool.PrinterOutputPin — [pwm_tool <name>].
class PrinterPwmTool : public PrinterObject {
public:
    explicit PrinterPwmTool(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream _set_pin (lookahead callback body).
    void setPin(double printTime, double value);
    void cmdSetPin(GcodeCommand& gcmd);

    double scale_ = 1.;
    double lastValue_ = 0.;
    double lastPrintTime_ = 0.;
    std::shared_ptr<MCUQueuedPwm> mcuPin_;
};

/**
 * @brief Upstream pwm_cycle_time.MCU_pwm_cycle — software-PWM pin with a
 * runtime-changeable cycle time (SET_PIN CYCLE_TIME=).
 */
class MCUPwmCycle {
public:
    MCUPwmCycle(const PinParams& pinParams, double cycleTime,
                double startValue, double shutdownValue);

    Mcu* getMcu() const { return &mcu_; }
    /// Upstream set_pwm_cycle(print_time, value, cycle_time).
    void setPwmCycle(double printTime, double value, double cycleTime);

private:
    /// Upstream _build_config (registered as config callback).
    void buildConfig();

    Mcu& mcu_;
    double cycleTime_;
    std::optional<int> oid_;
    std::string pin_;
    int invert_ = 0;
    double startValue_ = 0., shutdownValue_ = 0.;
    int64_t lastClock_ = 0;
    int64_t cycleTicks_ = 0;
    std::optional<McuCommand> setCmd_;
    std::optional<McuCommand> setCycleTicksCmd_;
};

/// Upstream pwm_cycle_time.PrinterOutputPWMCycle — [pwm_cycle_time <name>].
class PrinterOutputPwmCycle : public PrinterObject {
public:
    explicit PrinterOutputPwmCycle(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

private:
    /// Upstream _set_pin (lookahead callback body).
    void setPin(double printTime, double value, double cycleTime);
    void cmdSetPin(GcodeCommand& gcmd);

    double scale_ = 1.;
    double lastValue_ = 0.;
    double lastCycleTime_ = 0., defaultCycleTime_ = 0.;
    double lastPrintTime_ = 0.;
    std::unique_ptr<MCUPwmCycle> mcuPin_;
};

/// Upstream static_digital_output.PrinterStaticDigitalOut.
class PrinterStaticDigitalOut : public PrinterObject {
public:
    explicit PrinterStaticDigitalOut(ConfigWrapper& config);
};

/// Upstream static_pwm_clock.PrinterClockOutputPin.
class PrinterStaticPwmClock : public PrinterObject {
public:
    explicit PrinterStaticPwmClock(ConfigWrapper& config);

private:
    /// Upstream _build_config (registered as config callback).
    void buildConfig();

    std::string name_;
    Mcu* mcu_ = nullptr;
    std::shared_ptr<IPin> mcuPin_;
    double frequency_ = 100.;
};

/**
 * @brief Upstream multi_pin.PrinterMultiPin — virtual pin chip that fans
 * one logical pin out to a list of physical pins.  Registered as the
 * 'multi_pin' chip; [multi_pin <name>] sections are looked up by pin
 * name and expanded lazily on first setup_pin.
 */
class PrinterMultiPin : public PrinterObject, public IPinChip, public IPin {
public:
    explicit PrinterMultiPin(ConfigWrapper& config);
    /// Called by the module factory so setup_pin can return `self`.
    void setSelf(std::shared_ptr<PrinterMultiPin> self)
    {
        self_ = std::move(self);
    }

    // -- IPinChip ---------------------------------------------------------
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

    // -- IPin (forwards to all child pins, upstream duck-typed fan-out) --
    Mcu* getMcu() override;
    void setupMaxDuration(double maxDuration) override;
    void setupCycleTime(double cycleTime,
                        bool hardwarePwm = false) override;
    void setupStartValue(double startValue,
                         double shutdownValue) override;
    double nextAlignedPrintTime(double printTime,
                                double allowEarly = 0.) override;
    void setPwm(double printTime, double value) override;
    void setDigital(double printTime, double value) override;

private:
    std::vector<std::string> pinList_;
    std::string pinType_;
    std::vector<std::shared_ptr<IPin>> mcuPins_;
    std::weak_ptr<PrinterMultiPin> self_;
};

/// Registers the KLIPPY-045 pin/output modules:
/// output_pin, servo, pwm_tool, pwm_cycle_time, static_digital_output,
/// static_pwm_clock, multi_pin.
void registerOutputPinModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
