// OutputPin.cpp — master port of the shared support machinery of
// klippy/extras/output_pin.py (pinned Klipper commit ce7002b):
// GCodeRequestQueue and PrinterTemplateEvaluator.

#include "tether/klipper/host/OutputPin.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <format>
#include <sstream>
#include <stdexcept>

#include "tether/klipper/host/DisplayTemplates.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/StepperSync.hpp"

namespace tether::klipper::host {
namespace {

/// Time between each template update (upstream RENDER_TIME).
constexpr double kRenderTime = 0.500;

/// Upstream config.get_name().split()[1] — second whitespace word.
std::string secondWord(const std::string& section)
{
    std::istringstream iss(section);
    std::string word;
    if (!(iss >> word) || !(iss >> word))
        throw ConfigError("section name '" + section + "' is not valid");
    return word;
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

/// config.getfloat(name, default, minval=, maxval=, above=, below=).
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

/// gcmd.get_float(name, minval=, maxval=) with no default (required).
double gcmdRequiredFloat(GcodeCommand& gcmd, const std::string& name,
                         double minval, double maxval)
{
    if (gcmd.params().find(name) == nullptr)
        throw CommandError("Error on '" + gcmd.commandLine() +
                           "': missing " + name);
    return gcmd.getFloat(name, 0., minval, maxval);
}

/// ppins.setup_pin(...) -> IPin (throws when the chip returned a pin
/// object that does not implement the pin interface).
std::shared_ptr<IPin> setupIPin(PrinterPins& ppins,
                                const std::string& pinType,
                                const std::string& pinDesc)
{
    auto obj = ppins.setupPin(pinType, pinDesc);
    auto pin = std::dynamic_pointer_cast<IPin>(obj);
    if (!pin)
        throw PinError("pin '" + pinDesc + "' is not a " + pinType +
                       " capable pin");
    return pin;
}

/// pin_params['chip'] must be an MCU for the queued/cycle-time pin
/// wrappers (upstream assumes the chip provides alloc_command_queue).
Mcu& pinChipMcu(const PinParams& params)
{
    auto* mcu = dynamic_cast<Mcu*>(params.chip);
    if (mcu == nullptr)
        throw PinError("pin chip '" + params.chipName +
                       "' is not an MCU");
    return *mcu;
}

/// Integer ParamValue for wire commands.
protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// Look up the toolhead for lookahead-callback scheduling
/// (upstream toolhead.register_lookahead_callback).
ToolHead* lookupToolHead(Printer* printer)
{
    auto obj = printer->lookupObject("toolhead", nullptr);
    auto* th = dynamic_cast<ToolHead*>(obj.get());
    if (th == nullptr)
        throw CommandError("toolhead object not available");
    return th;
}

} // namespace

// ---------------------------------------------------------------------------
// GCodeRequestQueue (upstream output_pin.GCodeRequestQueue)
// ---------------------------------------------------------------------------

GCodeRequestQueue::GCodeRequestQueue(ConfigWrapper& config, Mcu& mcu,
                                     ApplyCallback callback)
    : printer_(config.getPrinter())
    , mcu_(&mcu)
    , callback_(std::move(callback))
{
    // Upstream: self.motion_queuing = printer.load_object(config,
    //     'motion_queuing')
    auto mqObj = printer_->loadObject(config, "motion_queuing");
    motionQueuing_ =
        dynamic_cast<motion::MotionQueuing*>(mqObj.get());
    if (motionQueuing_ == nullptr)
        throw ConfigError("motion_queuing object has unexpected type");
    flushCallbackId_ = motionQueuing_->registerFlushCallback(
        [this](double mustFlushTime, double maxStepGenTime) {
            flushNotification(mustFlushTime, maxStepGenTime);
        });
    // Upstream: toolhead resolved lazily at klippy:connect; ToolHead
    // objects persist for the printer lifetime so a lookup at request
    // time is equivalent.
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });
}

void GCodeRequestQueue::handleConnect()
{
    // Upstream: self.toolhead = self.printer.lookup_object('toolhead').
    // The toolhead is looked up lazily in queueGcodeRequest instead —
    // identical once klippy:connect has fired.
}

void GCodeRequestQueue::queueRequest(double printTime, double value)
{
    rqueue_.emplace_back(printTime, value);
    motionQueuing_->noteMcuMovequeueActivity(printTime, false);
}

void GCodeRequestQueue::queueGcodeRequest(double value)
{
    auto toolheadObj = printer_->lookupObject("toolhead", nullptr);
    auto* toolhead = dynamic_cast<ToolHead*>(toolheadObj.get());
    if (toolhead == nullptr)
        throw CommandError("toolhead object not available");
    toolhead->registerLookaheadCallback(
        [this, value](double printTime) { queueRequest(printTime, value); });
}

void GCodeRequestQueue::sendAsyncRequest(
    double value, std::optional<double> printTime)
{
    const double minSchedTime = mcu_->minScheduleTime();
    double pt;
    if (printTime.has_value()) {
        pt = *printTime;
    } else {
        const double systime = printer_->reactor().monotonic();
        pt = mcu_->estimatedPrintTime(systime + minSchedTime);
    }
    while (true) {
        const double nextTime = std::max(pt, nextMinFlushTime_);
        // Invoke callback for the request
        std::string action = "normal";
        double nextMinTime = 0.;
        auto ret = callback_(nextTime, value);
        if (ret.has_value()) {
            action = ret->first;
            nextMinTime = ret->second;
            nextMinFlushTime_ =
                std::max(nextMinFlushTime_, nextMinTime);
            if (action == "discard")
                break;
            if (action == "reschedule")
                continue;
        }
        nextMinFlushTime_ =
            std::max(nextMinFlushTime_, nextTime + minSchedTime);
        if (action != "repeat")
            break;
    }
}

void GCodeRequestQueue::flushNotification(double mustFlushTime,
                                          double /*maxStepGenTime*/)
{
    const double minSchedTime = mcu_->minScheduleTime();
    auto& rqueue = rqueue_;
    while (!rqueue.empty()) {
        const double nextTime =
            std::max(rqueue.front().first, nextMinFlushTime_);
        if (nextTime > mustFlushTime)
            return;
        // Skip requests that have been overridden with a following
        // request
        size_t pos = 0;
        while (pos + 1 < rqueue.size() &&
               rqueue[pos + 1].first <= nextTime)
            ++pos;
        const double reqVal = rqueue[pos].second;
        // Invoke callback for the request
        auto ret = callback_(nextTime, reqVal);
        if (ret.has_value()) {
            const auto& [action, nextMinTime] = *ret;
            nextMinFlushTime_ =
                std::max(nextMinFlushTime_, nextMinTime);
            if (action == "discard") {
                rqueue.erase(rqueue.begin(),
                             rqueue.begin() +
                                 static_cast<std::ptrdiff_t>(pos + 1));
                continue;
            }
            if (action == "reschedule") {
                rqueue.erase(rqueue.begin(),
                             rqueue.begin() +
                                 static_cast<std::ptrdiff_t>(pos));
                continue;
            }
            if (action == "repeat")
                --pos;
        }
        rqueue.erase(rqueue.begin(),
                     rqueue.begin() +
                         static_cast<std::ptrdiff_t>(pos + 1));
        nextMinFlushTime_ =
            std::max(nextMinFlushTime_, nextTime + minSchedTime);
        // Ensure following queue items are flushed
        motionQueuing_->noteMcuMovequeueActivity(nextMinFlushTime_, false);
    }
}

// ---------------------------------------------------------------------------
// PrinterTemplateEvaluator (upstream output_pin.PrinterTemplateEvaluator)
// ---------------------------------------------------------------------------

PrinterTemplateEvaluator::PrinterTemplateEvaluator(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    // Upstream: dtemplates = display.lookup_display_templates(config)
    auto dtObj = lookupDisplayTemplates(config);
    displayTemplates_ = dtObj.get();
    // Upstream: gcode_macro = printer.load_object(config, 'gcode_macro')
    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (gcodeMacro_ == nullptr)
        throw ConfigError("gcode_macro object has unexpected type");
}

void PrinterTemplateEvaluator::activateTimer()
{
    if (renderTimer_ || activeTemplates_.empty())
        return;
    renderTimer_ = printer_->reactor().registerTimer(
        [this](double eventtime) { return render(eventtime); },
        Reactor::NOW);
}

void PrinterTemplateEvaluator::setTemplate(
    const void* owner, const GcodeCommand& gcmd,
    TemplateCallback callback, FlushCallback flushCallback)
{
    // Upstream gcmd.get("TEMPLATE") — required; a missing param errors
    // (SET_LED_TEMPLATE relies on this), while an empty value is falsy
    // and takes the template=None (deactivate) branch.
    const std::string tplName = gcmd.get("TEMPLATE");
    if (tplName.empty()) {
        // Upstream: template=None removes the callback's entry.
        activeTemplates_.erase(owner);
        return;
    }
    auto resolved = displayTemplates_->resolveTemplate(tplName);
    if (!resolved)
        throw CommandError("Unknown display_template '" + tplName + "'");
    const auto& [templateName, templateParams] = *resolved;

    // PARAM_* gcode args -> ast.literal_eval values validated against the
    // template's declared param_* options.
    std::map<std::string, StatusValue> lparams;
    for (const auto& [p, v] : gcmd.params().entries()) {
        if (p.rfind("PARAM_", 0) != 0)
            continue;
        std::string lp = p;
        for (char& c : lp)
            c = static_cast<char>(std::tolower(
                static_cast<unsigned char>(c)));
        if (templateParams.find(lp) == templateParams.end())
            throw CommandError(
                "Invalid display_template parameter: " + lp);
        StatusValue literal;
        try {
            literal = parsePythonLiteral(v);
        } catch (const LiteralError&) {
            throw CommandError("Unable to parse '" + v +
                               "' as a literal");
        }
        lparams[lp] = std::move(literal);
    }

    // Cache uid: (template, sorted lparams) — upstream dedups identical
    // renders within one pass.
    std::string cacheKey = templateName;
    for (const auto& [k, val] : lparams) {
        cacheKey += '\x1f';
        cacheKey += k;
        cacheKey += '=';
        try {
            cacheKey += statusValueToJson(val);
        } catch (const LiteralError&) {
            cacheKey += '?';
        }
    }

    ActiveTemplate entry;
    entry.cacheKey = cacheKey;
    entry.templateName = templateName;
    // Upstream DisplayTemplate.render merges param_* defaults with the
    // lparams override: defaults first, caller params win.  StatusValue
    // is move-only — clone into the stored map.
    for (const auto& [k, v] : templateParams)
        entry.params[k] = cloneStatusValue(v);
    for (auto& [k, v] : lparams)
        entry.params[k] = cloneStatusValue(v);
    entry.callback = std::move(callback);
    entry.flushCallback = std::move(flushCallback);
    activeTemplates_[owner] = std::move(entry);
    activateTimer();
}

double PrinterTemplateEvaluator::render(double eventtime)
{
    if (activeTemplates_.empty()) {
        // Nothing to do - unregister timer
        printer_->reactor().unregisterTimer(renderTimer_);
        renderTimer_ = nullptr;
        return Reactor::NEVER;
    }

    // Shared render context: printer status source + action_* callbacks,
    // without macro params/rawparams (upstream create_template_context).
    TemplateRenderInput baseInput;
    baseInput.printerStatus = gcodeMacro_->statusSource();
    baseInput.actions = gcodeMacro_->templateActions();
    baseInput.includeMacroParams = false;
    baseInput.exposeRenderCallable = true;
    baseInput.resolveDisplayTemplate =
        [this](const std::string& name)
            -> std::optional<std::pair<
                std::string, std::map<std::string, StatusValue>>> {
        return displayTemplates_->resolveTemplate(name);
    };

    // Render all templates (upstream caches identical uids per pass).
    std::map<std::string, std::string> renderCache;
    std::vector<FlushCallback> flushCallbacks;
    for (auto& [owner, entry] : activeTemplates_) {
        (void)owner;
        std::string text;
        auto cached = renderCache.find(entry.cacheKey);
        if (cached != renderCache.end()) {
            text = cached->second;
        } else {
            // TemplateRenderInput holds move-only StatusValue maps —
            // copy the scalar/callable fields explicitly instead.
            TemplateRenderInput input;
            input.printerStatus = baseInput.printerStatus;
            input.rawparams = baseInput.rawparams;
            input.includeMacroParams = baseInput.includeMacroParams;
            input.exposeRenderCallable = baseInput.exposeRenderCallable;
            input.resolveDisplayTemplate =
                baseInput.resolveDisplayTemplate;
            input.actions = baseInput.actions;
            for (const auto& [k, v] : entry.params)
                input.variables[k] = cloneStatusValue(v);
            auto rendered = gcodeMacro_->engine().render(
                entry.templateName, input);
            if (!rendered) {
                printer_->log("display template render error: " +
                              rendered.error().message());
                text.clear();
            } else {
                text = *rendered;
            }
            renderCache[entry.cacheKey] = text;
        }
        if (entry.flushCallback)
            flushCallbacks.push_back(entry.flushCallback);
        if (entry.callback)
            entry.callback(text);
    }
    // Invoke optional flush callbacks
    for (auto& cb : flushCallbacks)
        cb();
    return eventtime + kRenderTime;
}

std::shared_ptr<PrinterTemplateEvaluator>
lookupTemplateEvaluator(ConfigWrapper& config)
{
    Printer* printer = config.getPrinter();
    auto existing = printer->lookupObject("template_evaluator", nullptr);
    auto* te =
        dynamic_cast<PrinterTemplateEvaluator*>(existing.get());
    if (te != nullptr)
        return std::static_pointer_cast<PrinterTemplateEvaluator>(
            existing);
    auto created =
        std::make_shared<PrinterTemplateEvaluator>(config);
    printer->addObject("template_evaluator", created);
    return created;
}

// ---------------------------------------------------------------------------
// output_pin.py — PrinterOutputPin ([output_pin <name>])
// ---------------------------------------------------------------------------

PrinterOutputPin::PrinterOutputPin(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);
    // Determine pin type
    isPwm_ = config.getBoolOr("pwm", false).value_or(false);
    Mcu* mcu = nullptr;
    if (isPwm_) {
        mcuPin_ = setupIPin(ppins, "pwm", config.get("pin"));
        mcu = mcuPin_->getMcu();
        const double maxDuration = mcu->maxNominalDuration();
        const double cycleTime =
            cfgFloat(config, "cycle_time", 0.100, std::nullopt,
                     maxDuration, 0.);
        const bool hardwarePwm =
            config.getBoolOr("hardware_pwm", false).value_or(false);
        mcuPin_->setupCycleTime(cycleTime, hardwarePwm);
        scale_ = cfgFloat(config, "scale", 1., std::nullopt, std::nullopt,
                          0.);
    } else {
        mcuPin_ = setupIPin(ppins, "digital_out", config.get("pin"));
        mcu = mcuPin_->getMcu();
        scale_ = 1.;
    }
    mcuPin_->setupMaxDuration(0.);
    // Determine start and shutdown values
    lastValue_ = cfgFloat(config, "value", 0., 0., scale_) / scale_;
    const double shutdownValue =
        cfgFloat(config, "shutdown_value", 0., 0., scale_) / scale_;
    mcuPin_->setupStartValue(lastValue_, shutdownValue);
    // Create gcode request queue
    gcrq_ = std::make_unique<GCodeRequestQueue>(
        config, *mcu,
        [this](double printTime, double value) {
            return setPin(printTime, value);
        });
    // Template handling
    templateEval_ = lookupTemplateEvaluator(config);
    // Register commands
    const std::string pinName = secondWord(config.getName());
    auto* gcode = lookupGcode(printer);
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_PIN", "PIN", pinName,
        [this](GcodeCommand& gcmd) { cmdSetPin(gcmd); },
        "Set the value of an output pin");
}

StatusMap PrinterOutputPin::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["value"] = statusDouble(lastValue_);
    return res;
}

std::optional<std::pair<std::string, double>> PrinterOutputPin::setPin(
    double printTime, double value)
{
    if (value == lastValue_)
        return std::make_pair("discard", 0.);
    lastValue_ = value;
    if (isPwm_)
        mcuPin_->setPwm(printTime, value);
    else
        mcuPin_->setDigital(printTime, value);
    return std::nullopt;
}

void PrinterOutputPin::templateUpdate(const std::string& text)
{
    double value = 0.;
    try {
        value = parseTemplateFloat(text);
    } catch (const std::exception&) {
        getPrinter()->log("output_pin template render error");
        value = 0.;
    }
    gcrq_->sendAsyncRequest(value);
}

void PrinterOutputPin::cmdSetPin(GcodeCommand& gcmd)
{
    const bool hasValue = gcmd.params().find("VALUE") != nullptr;
    const bool hasTemplate = gcmd.params().find("TEMPLATE") != nullptr;
    if (hasValue == hasTemplate)
        throw CommandError(
            "SET_PIN command must specify VALUE or TEMPLATE");
    // Check for template setting
    if (hasTemplate) {
        templateEval_->setTemplate(
            this, gcmd,
            [this](const std::string& text) { templateUpdate(text); });
        return;
    }
    // Read requested value
    double value = gcmdRequiredFloat(gcmd, "VALUE", 0., scale_) / scale_;
    if (!isPwm_ && value != 0. && value != 1.)
        throw CommandError("Invalid pin value");
    // Queue requested value
    gcrq_->queueGcodeRequest(value);
}

// ---------------------------------------------------------------------------
// servo.py — PrinterServo ([servo <name>])
// ---------------------------------------------------------------------------

namespace {
/// Upstream servo.SERVO_SIGNAL_PERIOD / RESCHEDULE_SLACK.
constexpr double kServoSignalPeriod = 0.020;
constexpr double kServoRescheduleSlack = 0.000500;
} // namespace

PrinterServo::PrinterServo(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);
    // Upstream: above=0./min_width, below=SERVO_SIGNAL_PERIOD (strict).
    minWidth_ = cfgFloat(config, "minimum_pulse_width", .001,
                         std::nullopt, std::nullopt, 0.,
                         kServoSignalPeriod);
    maxWidth_ = cfgFloat(config, "maximum_pulse_width", .002,
                         std::nullopt, std::nullopt, minWidth_,
                         kServoSignalPeriod);
    maxAngle_ = cfgFloat(config, "maximum_servo_angle", 180.);
    angleToWidth_ = (maxWidth_ - minWidth_) / maxAngle_;
    widthToValue_ = 1. / kServoSignalPeriod;
    lastValue_ = 0.;
    double initialPwm = 0.;
    const auto iangle =
        config.getFloatOr("initial_angle", std::nullopt, 0., 360.);
    if (iangle.has_value()) {
        initialPwm = getPwmFromAngle(*iangle);
    } else {
        const double iwidth =
            cfgFloat(config, "initial_pulse_width", 0., 0., maxWidth_);
        initialPwm = getPwmFromPulseWidth(iwidth);
    }
    // Setup mcu_servo pin
    mcuServo_ = setupIPin(ppins, "pwm", config.get("pin"));
    mcuServo_->setupMaxDuration(0.);
    mcuServo_->setupCycleTime(kServoSignalPeriod);
    mcuServo_->setupStartValue(initialPwm, 0.);
    // Create gcode request queue
    gcrq_ = std::make_unique<GCodeRequestQueue>(
        config, *mcuServo_->getMcu(),
        [this](double printTime, double value) {
            return setPwm(printTime, value);
        });
    // Register commands
    const std::string servoName = secondWord(config.getName());
    auto* gcode = lookupGcode(printer);
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_SERVO", "SERVO", servoName,
        [this](GcodeCommand& gcmd) { cmdSetServo(gcmd); },
        "Set servo angle");
}

StatusMap PrinterServo::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["value"] = statusDouble(lastValue_);
    return res;
}

std::optional<std::pair<std::string, double>> PrinterServo::setPwm(
    double printTime, double value)
{
    if (value == lastValue_)
        return std::make_pair("discard", 0.);
    const double alignedPtime = mcuServo_->nextAlignedPrintTime(
        printTime, kServoRescheduleSlack);
    if (alignedPtime > printTime + kServoRescheduleSlack)
        return std::make_pair("reschedule", alignedPtime);
    lastValue_ = value;
    mcuServo_->setPwm(alignedPtime, value);
    return std::nullopt;
}

double PrinterServo::getPwmFromAngle(double angle) const
{
    angle = std::max(0., std::min(maxAngle_, angle));
    const double width = minWidth_ + angle * angleToWidth_;
    return width * widthToValue_;
}

double PrinterServo::getPwmFromPulseWidth(double width) const
{
    if (width != 0.)
        width = std::max(minWidth_, std::min(maxWidth_, width));
    return width * widthToValue_;
}

void PrinterServo::cmdSetServo(GcodeCommand& gcmd)
{
    double value;
    if (gcmd.params().find("WIDTH") != nullptr) {
        value = getPwmFromPulseWidth(gcmd.getFloat("WIDTH"));
    } else {
        value = getPwmFromAngle(gcmd.getFloat("ANGLE"));
    }
    gcrq_->queueGcodeRequest(value);
}

// ---------------------------------------------------------------------------
// pwm_tool.py — MCU_queued_pwm + PrinterOutputPin ([pwm_tool <name>])
// ---------------------------------------------------------------------------

MCUQueuedPwm::MCUQueuedPwm(ConfigWrapper& config,
                           const PinParams& pinParams)
    : PrinterObject(config.getPrinter())
    , mcu_(pinChipMcu(pinParams))
{
    pin_ = pinParams.pin;
    invert_ = pinParams.invert;
    startValue_ = shutdownValue_ =
        static_cast<double>(invert_ != 0 ? 1 : 0);
    oid_ = mcu_.createOid();
    // Upstream: printer = mcu.get_printer(); motion_queuing load +
    // allocate_syncemitter(mcu, config.get_name(), alloc_stepcompress=False)
    auto mqObj = getPrinter()->loadObject(config, "motion_queuing");
    motionQueuing_ =
        dynamic_cast<motion::MotionQueuing*>(mqObj.get());
    if (motionQueuing_ == nullptr)
        throw ConfigError("motion_queuing object has unexpected type");
    syncemitter_ = motionQueuing_->allocateSyncEmitter(
        mcu_, config.getName(), false);
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void MCUQueuedPwm::setupCycleTime(double cycleTime, bool hardwarePwm)
{
    cycleTime_ = cycleTime;
    hardwarePwm_ = hardwarePwm;
}

void MCUQueuedPwm::setupStartValue(double startValue,
                                   double shutdownValue)
{
    if (invert_ != 0) {
        startValue = 1. - startValue;
        shutdownValue = 1. - shutdownValue;
    }
    startValue_ = std::max(0., std::min(1., startValue));
    shutdownValue_ = std::max(0., std::min(1., shutdownValue));
}

void MCUQueuedPwm::buildConfig()
{
    if (maxDuration_ != 0. && startValue_ != shutdownValue_)
        throw ConfigError(
            "Pin with max duration must have start value equal to"
            " shutdown value");
    const auto cmdQueue = mcu_.allocCommandQueue();
    const double curtime = getPrinter()->reactor().monotonic();
    const double printtime = mcu_.estimatedPrintTime(curtime);
    lastClock_ = mcu_.printTimeToClock(printtime + 0.200);
    const int64_t cycleTicks = mcu_.secondsToClock(cycleTime_);
    if (cycleTicks >= (int64_t{1} << 31))
        throw ConfigError("PWM pin cycle time too large");
    durationTicks_ = mcu_.secondsToClock(maxDuration_);
    if (durationTicks_ >= (int64_t{1} << 31))
        throw ConfigError("PWM pin max duration too large");
    if (durationTicks_ != 0)
        flushCallbackId_ = motionQueuing_->registerFlushCallback(
            [this](double mustFlushTime, double maxStepGenTime) {
                flushNotification(mustFlushTime, maxStepGenTime);
            });
    char buf[512];
    if (hardwarePwm_) {
        pwmMax_ = mcu_.serial().getConstantFloat("PWM_MAX");
        defaultValue_ = shutdownValue_ * pwmMax_;
        std::snprintf(
            buf, sizeof(buf),
            "config_pwm_out oid=%d pin=%s cycle_ticks=%lld value=%d"
            " default_value=%d max_duration=%lld",
            *oid_, pin_.c_str(), static_cast<long long>(cycleTicks),
            static_cast<int>(startValue_ * pwmMax_),
            static_cast<int>(defaultValue_),
            static_cast<long long>(durationTicks_));
        mcu_.addConfigCmd(buf);
        lastValue_ =
            static_cast<int>(startValue_ * pwmMax_ + 0.5);
        std::snprintf(buf, sizeof(buf),
                      "queue_pwm_out oid=%d clock=%lld value=%d",
                      *oid_, static_cast<long long>(lastClock_),
                      static_cast<int>(lastValue_));
        mcu_.addConfigCmd(buf, false, true);
        setCmdTag_ = mcu_
                         .lookupCommand(
                             "queue_pwm_out oid=%c clock=%u value=%hu",
                             cmdQueue)
                         .commandTag();
        return;
    }
    // Software PWM
    if (shutdownValue_ != 0. && shutdownValue_ != 1.)
        throw ConfigError(
            "shutdown value must be 0.0 or 1.0 on soft pwm");
    std::snprintf(
        buf, sizeof(buf),
        "config_digital_out oid=%d pin=%s value=%d"
        " default_value=%d max_duration=%lld",
        *oid_, pin_.c_str(), startValue_ >= 1.0 ? 1 : 0,
        shutdownValue_ >= 0.5 ? 1 : 0,
        static_cast<long long>(durationTicks_));
    mcu_.addConfigCmd(buf);
    defaultValue_ = static_cast<double>(
                        shutdownValue_ >= 0.5 ? 1 : 0) *
                    static_cast<double>(cycleTicks);
    std::snprintf(buf, sizeof(buf),
                  "set_digital_out_pwm_cycle oid=%d cycle_ticks=%lld",
                  *oid_, static_cast<long long>(cycleTicks));
    mcu_.addConfigCmd(buf);
    pwmMax_ = static_cast<double>(cycleTicks);
    lastValue_ =
        static_cast<int>(startValue_ * pwmMax_ + 0.5);
    std::snprintf(buf, sizeof(buf),
                  "queue_digital_out oid=%d clock=%lld on_ticks=%d",
                  *oid_, static_cast<long long>(lastClock_),
                  static_cast<int>(lastValue_));
    mcu_.addConfigCmd(buf, true);
    setCmdTag_ = mcu_
                     .lookupCommand(
                         "queue_digital_out oid=%c clock=%u on_ticks=%u",
                         cmdQueue)
                     .commandTag();
}

void MCUQueuedPwm::sendUpdate(int64_t clock, int32_t val)
{
    lastClock_ = std::max(lastClock_, clock);
    lastValue_ = val;
    if (setCmdTag_ == 0)
        return; // before config finalization — upstream _set_cmd_tag is None
    // Upstream packs (cmd_tag, oid, clock & 0xffffffff, value) into the
    // syncemitter message queue.
    syncemitter_->queueMsg(
        static_cast<uint64_t>(clock), setCmdTag_,
        {*oid_, static_cast<int32_t>(clock & 0xffffffffLL), val});
    // Notify toolhead so that it will flush this update
    int64_t wakeclock = clock;
    if (lastValue_ != defaultValue_)
        // Continue flushing to resend time
        wakeclock += durationTicks_;
    const double wakePrintTime = mcu_.clockToPrintTime(wakeclock);
    motionQueuing_->noteMcuMovequeueActivity(wakePrintTime, false);
}

void MCUQueuedPwm::genIntermediateUpdates(int64_t clock)
{
    if (lastValue_ == defaultValue_)
        return;
    while (clock >= lastClock_ + durationTicks_)
        sendUpdate(lastClock_ + durationTicks_,
                   static_cast<int32_t>(lastValue_));
}

void MCUQueuedPwm::setPwm(double printTime, double value)
{
    const int64_t clock = mcu_.printTimeToClock(printTime);
    if (invert_ != 0)
        value = 1. - value;
    const int32_t v = static_cast<int32_t>(
        std::max(0., std::min(1., value)) * pwmMax_ + 0.5);
    if (durationTicks_ != 0)
        genIntermediateUpdates(clock - 1);
    sendUpdate(clock, v);
}

void MCUQueuedPwm::flushNotification(double mustFlushTime,
                                     double /*maxStepGenTime*/)
{
    const int64_t clock = mcu_.printTimeToClock(mustFlushTime);
    genIntermediateUpdates(clock);
}

PrinterPwmTool::PrinterPwmTool(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);
    // Determine pin type
    const PinParams pinParams =
        ppins.lookupPin(config.get("pin"), true);
    Mcu& mcu = pinChipMcu(pinParams);
    mcuPin_ = std::make_shared<MCUQueuedPwm>(config, pinParams);
    const double maxDuration = mcu.maxNominalDuration();
    const double cycleTime =
        cfgFloat(config, "cycle_time", 0.100, std::nullopt,
                 maxDuration, 0.);
    const bool hardwarePwm =
        config.getBoolOr("hardware_pwm", false).value_or(false);
    mcuPin_->setupCycleTime(cycleTime, hardwarePwm);
    scale_ = cfgFloat(config, "scale", 1., std::nullopt, std::nullopt,
                      0.);
    // Support mcu checking for maximum duration
    const double maxMcuDuration =
        cfgFloat(config, "maximum_mcu_duration", 0., 0.500,
                 maxDuration);
    mcuPin_->setupMaxDuration(maxMcuDuration);
    // Determine start and shutdown values
    lastValue_ = cfgFloat(config, "value", 0., 0., scale_) / scale_;
    const double shutdownValue =
        cfgFloat(config, "shutdown_value", 0., 0., scale_) / scale_;
    mcuPin_->setupStartValue(lastValue_, shutdownValue);
    // Register commands
    const std::string pinName = secondWord(config.getName());
    auto* gcode = lookupGcode(printer);
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_PIN", "PIN", pinName,
        [this](GcodeCommand& gcmd) { cmdSetPin(gcmd); },
        "Set the value of an output pin");
}

StatusMap PrinterPwmTool::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["value"] = statusDouble(lastValue_);
    return res;
}

void PrinterPwmTool::setPin(double printTime, double value)
{
    if (value == lastValue_)
        return;
    printTime = std::max(printTime, lastPrintTime_);
    mcuPin_->setPwm(printTime, value);
    lastValue_ = value;
    lastPrintTime_ = printTime;
}

void PrinterPwmTool::cmdSetPin(GcodeCommand& gcmd)
{
    // Read requested value
    const double value =
        gcmdRequiredFloat(gcmd, "VALUE", 0., scale_) / scale_;
    // Obtain print_time and apply requested settings
    lookupToolHead(getPrinter())->registerLookaheadCallback(
        [this, value](double printTime) { setPin(printTime, value); });
}

// ---------------------------------------------------------------------------
// pwm_cycle_time.py — MCU_pwm_cycle + PrinterOutputPWMCycle
// ---------------------------------------------------------------------------

MCUPwmCycle::MCUPwmCycle(const PinParams& pinParams, double cycleTime,
                         double startValue, double shutdownValue)
    : mcu_(pinChipMcu(pinParams))
    , cycleTime_(cycleTime)
{
    pin_ = pinParams.pin;
    invert_ = pinParams.invert;
    if (invert_ != 0) {
        startValue = 1. - startValue;
        shutdownValue = 1. - shutdownValue;
    }
    startValue_ = std::max(0., std::min(1., startValue));
    shutdownValue_ = std::max(0., std::min(1., shutdownValue));
    mcu_.registerConfigCallback([this] { buildConfig(); });
}

void MCUPwmCycle::buildConfig()
{
    const auto cmdQueue = mcu_.allocCommandQueue();
    const double curtime = mcu_.printer()->reactor().monotonic();
    const double printtime = mcu_.estimatedPrintTime(curtime);
    lastClock_ = mcu_.printTimeToClock(printtime + 0.200);
    const int64_t cycleTicks = mcu_.secondsToClock(cycleTime_);
    if (shutdownValue_ != 0. && shutdownValue_ != 1.)
        throw ConfigError(
            "shutdown value must be 0.0 or 1.0 on soft pwm");
    if (cycleTicks >= (int64_t{1} << 31))
        throw ConfigError("PWM pin cycle time too large");
    mcu_.requestMoveQueueSlot();
    oid_ = mcu_.createOid();
    char buf[512];
    std::snprintf(
        buf, sizeof(buf),
        "config_digital_out oid=%d pin=%s value=%d"
        " default_value=%d max_duration=%d",
        *oid_, pin_.c_str(), startValue_ >= 1.0 ? 1 : 0,
        shutdownValue_ >= 0.5 ? 1 : 0, 0);
    mcu_.addConfigCmd(buf);
    std::snprintf(buf, sizeof(buf),
                  "set_digital_out_pwm_cycle oid=%d cycle_ticks=%lld",
                  *oid_, static_cast<long long>(cycleTicks));
    mcu_.addConfigCmd(buf);
    cycleTicks_ = cycleTicks;
    const int svalue =
        static_cast<int>(startValue_ * cycleTicks + 0.5);
    std::snprintf(buf, sizeof(buf),
                  "queue_digital_out oid=%d clock=%lld on_ticks=%d",
                  *oid_, static_cast<long long>(lastClock_), svalue);
    mcu_.addConfigCmd(buf, true);
    setCmd_ = mcu_.lookupCommand(
        "queue_digital_out oid=%c clock=%u on_ticks=%u", cmdQueue);
    setCycleTicksCmd_ = mcu_.lookupCommand(
        "set_digital_out_pwm_cycle oid=%c cycle_ticks=%u", cmdQueue);
}

void MCUPwmCycle::setPwmCycle(double printTime, double value,
                              double cycleTime)
{
    const int64_t clock = mcu_.printTimeToClock(printTime);
    const int64_t minclock = lastClock_;
    // Send updated cycle_time if necessary
    const int64_t cycleTicks = mcu_.secondsToClock(cycleTime);
    if (cycleTicks != cycleTicks_) {
        if (cycleTicks >= (int64_t{1} << 31))
            throw CommandError("PWM cycle time too large");
        if (setCycleTicksCmd_)
            setCycleTicksCmd_->send({pi(*oid_), pi(cycleTicks)}, minclock,
                                    clock);
        cycleTicks_ = cycleTicks;
    }
    // Send pwm update
    if (invert_ != 0)
        value = 1. - value;
    const int64_t v = static_cast<int64_t>(
        std::max(0., std::min(1., value)) *
            static_cast<double>(cycleTicks_) +
        0.5);
    if (setCmd_)
        setCmd_->send({pi(*oid_), pi(clock), pi(v)}, lastClock_, clock);
    lastClock_ = clock;
}

PrinterOutputPwmCycle::PrinterOutputPwmCycle(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    Printer* printer = config.getPrinter();
    PrinterPins& ppins = *lookupPins(printer);
    scale_ = cfgFloat(config, "scale", 1., std::nullopt, std::nullopt,
                      0.);
    lastValue_ = cfgFloat(config, "value", 0., 0., scale_) / scale_;
    const double shutdownValue =
        cfgFloat(config, "shutdown_value", 0., 0., scale_) / scale_;
    const PinParams pinParams =
        ppins.lookupPin(config.get("pin"), true);
    Mcu& mcu = pinChipMcu(pinParams);
    const double maxDuration = mcu.maxNominalDuration();
    defaultCycleTime_ =
        cfgFloat(config, "cycle_time", 0.100, std::nullopt,
                 maxDuration, 0.);
    mcuPin_ = std::make_unique<MCUPwmCycle>(
        pinParams, defaultCycleTime_, lastValue_, shutdownValue);
    lastCycleTime_ = defaultCycleTime_;
    // Register commands
    const std::string pinName = secondWord(config.getName());
    auto* gcode = lookupGcode(printer);
    if (gcode == nullptr)
        throw ConfigError("gcode object not available");
    gcode->registerMuxCommand(
        "SET_PIN", "PIN", pinName,
        [this](GcodeCommand& gcmd) { cmdSetPin(gcmd); },
        "Set the value of an output pin");
}

StatusMap PrinterOutputPwmCycle::getStatus(double /*eventtime*/)
{
    StatusMap res;
    res.items["value"] = statusDouble(lastValue_);
    return res;
}

void PrinterOutputPwmCycle::setPin(double printTime, double value,
                                   double cycleTime)
{
    if (value == lastValue_ && cycleTime == lastCycleTime_)
        return;
    const double minSchedTime = mcuPin_->getMcu()->minScheduleTime();
    printTime = std::max(printTime, lastPrintTime_ + minSchedTime);
    mcuPin_->setPwmCycle(printTime, value, cycleTime);
    lastValue_ = value;
    lastCycleTime_ = cycleTime;
    lastPrintTime_ = printTime;
}

void PrinterOutputPwmCycle::cmdSetPin(GcodeCommand& gcmd)
{
    // Read requested value
    const double value =
        gcmdRequiredFloat(gcmd, "VALUE", 0., scale_) / scale_;
    const double maxDuration =
        mcuPin_->getMcu()->maxNominalDuration();
    const double cycleTime = gcmd.getFloat(
        "CYCLE_TIME", defaultCycleTime_, std::nullopt, maxDuration, 0.,
        std::nullopt);
    // Obtain print_time and apply requested settings
    const double v = value, ct = cycleTime;
    lookupToolHead(getPrinter())->registerLookaheadCallback(
        [this, v, ct](double printTime) { setPin(printTime, v, ct); });
}

// ---------------------------------------------------------------------------
// static_digital_output.py — PrinterStaticDigitalOut
// ---------------------------------------------------------------------------

PrinterStaticDigitalOut::PrinterStaticDigitalOut(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    PrinterPins& ppins = *lookupPins(config.getPrinter());
    for (const auto& pinDesc : config.getList("pins")) {
        const PinParams pinParams = ppins.lookupPin(pinDesc, true);
        Mcu& mcu = pinChipMcu(pinParams);
        mcu.addConfigCmd(std::format(
            "set_digital_out pin={} value={}", pinParams.pin,
            pinParams.invert ? 0 : 1));
    }
}

// ---------------------------------------------------------------------------
// static_pwm_clock.py — PrinterClockOutputPin
// ---------------------------------------------------------------------------

PrinterStaticPwmClock::PrinterStaticPwmClock(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , name_(config.getName())
{
    PrinterPins& ppins = *lookupPins(config.getPrinter());
    mcuPin_ = setupIPin(ppins, "pwm", config.get("pin"));
    mcu_ = mcuPin_->getMcu();
    frequency_ = cfgFloat(config, "frequency", 100., std::nullopt,
                          520000000., 1. / 0.3);
    mcuPin_->setupCycleTime(1. / frequency_, true);
    mcuPin_->setupMaxDuration(0.);
    mcuPin_->setupStartValue(0.5, 0.5);
    mcu_->registerConfigCallback([this] { buildConfig(); });
}

void PrinterStaticPwmClock::buildConfig()
{
    const int64_t mcuFreq = mcu_->secondsToClock(1.0);
    const int64_t cycleTicks = static_cast<int64_t>(
        std::floor(static_cast<double>(mcuFreq) / frequency_));
    // validate frequency
    const int64_t mcuFreqRev = static_cast<int64_t>(
        static_cast<double>(cycleTicks) * frequency_);
    if (mcuFreqRev != mcuFreq)
        throw ConfigError(std::format(
            "# Frequency output must be without remainder, {} != {}\n"
            "[{}]\nfrequency = {}\n",
            mcuFreq, mcuFreqRev, name_, frequency_));
    const int value =
        static_cast<int>(0.5 * static_cast<double>(cycleTicks));
    const double ratio =
        static_cast<double>(value) / static_cast<double>(cycleTicks);
    if (ratio < 0.4)
        getPrinter()->log(std::format(
            "[{}] pulse width < 40%", name_));
    if (ratio > 0.6)
        getPrinter()->log(std::format(
            "[{}] pulse width > 60%", name_));
}

// ---------------------------------------------------------------------------
// multi_pin.py — PrinterMultiPin
// ---------------------------------------------------------------------------

PrinterMultiPin::PrinterMultiPin(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    PrinterPins& ppins = *lookupPins(config.getPrinter());
    try {
        ppins.registerChip("multi_pin", this);
    } catch (const PinError&) {
        // Upstream swallows duplicate chip registration (first wins).
    }
    pinList_ = config.getList("pins");
}

std::shared_ptr<PrinterObject> PrinterMultiPin::setupPin(
    const std::string& pinType, const PinParams& params)
{
    Printer* printer = getPrinter();
    PrinterPins& ppins = *lookupPins(printer);
    const std::string& pinName = params.pin;
    auto pinObj = printer->lookupObject("multi_pin " + pinName, nullptr);
    auto* pin = dynamic_cast<PrinterMultiPin*>(pinObj.get());
    if (pin != this) {
        if (pin == nullptr) {
            if (!pinObj)
                throw PinError("multi_pin " + pinName +
                               " not configured");
            throw PinError("multi_pin " + pinName +
                           " is not a multi_pin object");
        }
        return pin->setupPin(pinType, params);
    }
    if (!pinType_.empty())
        throw PinError("Can't setup multi_pin " + pinName + " twice");
    pinType_ = pinType;
    const std::string prefix = params.invert ? "!" : "";
    for (const auto& pinDesc : pinList_) {
        auto childObj = ppins.setupPin(pinType, prefix + pinDesc);
        auto child = std::dynamic_pointer_cast<IPin>(childObj);
        if (!child)
            throw PinError("multi_pin child pin is not a supported "
                           "pin type");
        mcuPins_.push_back(std::move(child));
    }
    auto self = self_.lock();
    if (!self)
        throw PinError("multi_pin self reference expired");
    return std::static_pointer_cast<PrinterObject>(self);
}

Mcu* PrinterMultiPin::getMcu()
{
    if (mcuPins_.empty())
        throw PinError("multi_pin has no pins");
    return mcuPins_.front()->getMcu();
}

void PrinterMultiPin::setupMaxDuration(double maxDuration)
{
    for (auto& pin : mcuPins_)
        pin->setupMaxDuration(maxDuration);
}

void PrinterMultiPin::setupCycleTime(double cycleTime, bool hardwarePwm)
{
    for (auto& pin : mcuPins_)
        pin->setupCycleTime(cycleTime, hardwarePwm);
}

void PrinterMultiPin::setupStartValue(double startValue,
                                      double shutdownValue)
{
    for (auto& pin : mcuPins_)
        pin->setupStartValue(startValue, shutdownValue);
}

double PrinterMultiPin::nextAlignedPrintTime(double printTime,
                                             double /*allowEarly*/)
{
    // Upstream returns print_time directly (no child alignment).
    return printTime;
}

void PrinterMultiPin::setPwm(double printTime, double value)
{
    for (auto& pin : mcuPins_)
        pin->setPwm(printTime, value);
}

void PrinterMultiPin::setDigital(double printTime, double value)
{
    for (auto& pin : mcuPins_)
        pin->setDigital(printTime, value);
}

// ---------------------------------------------------------------------------
// Module registration (upstream load_config / load_config_prefix)
// ---------------------------------------------------------------------------

void registerOutputPinModules(ModuleRegistry& registry)
{
    registry.registerModule(
        "output_pin", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterOutputPin>(config);
        });
    registry.registerModule(
        "servo", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterServo>(config);
        });
    registry.registerModule(
        "pwm_tool", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterPwmTool>(config);
        });
    registry.registerModule(
        "pwm_cycle_time", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterOutputPwmCycle>(config);
        });
    registry.registerModule(
        "static_digital_output", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterStaticDigitalOut>(config);
        });
    registry.registerModule(
        "static_pwm_clock", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterStaticPwmClock>(config);
        });
    registry.registerModule(
        "multi_pin", ModuleKind::PrefixRequired, {},
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            auto pin = std::make_shared<PrinterMultiPin>(config);
            pin->setSelf(pin);
            return pin;
        });
}

} // namespace tether::klipper::host
