// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file InputShaper.cpp
 * @brief Port of klippy/extras/input_shaper.py (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb).
 */

#include "tether/klipper/host/InputShaper.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <memory>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/motion/MotionBackend.hpp"
#include "tether/klipper/motion/TetherMotionBackend.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream gcmd.error(msg) — CommandError carries "Error on '...': msg".
[[noreturn]] void gcmdError(const GcodeCommand& gcmd, const std::string& msg)
{
    throw CommandError("Error on '" + gcmd.commandLine() + "': " + msg);
}

std::string toLower(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(
            std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool tetherBackendActive(const ToolHead* th)
{
    return th && th->motionBackend() &&
           th->motionBackend()->kind() ==
               motion::MotionBackendKind::TetherKernel;
}

motion::TetherMotionBackend* tetherBackendOf(const ToolHead* th)
{
    if (!tetherBackendActive(th))
        return nullptr;
    return dynamic_cast<motion::TetherMotionBackend*>(
        th->motionBackend());
}

std::string asStatusString(const StatusValue& v)
{
    if (const auto* s = std::get_if<std::string>(&v.data))
        return *s;
    return {};
}

} // namespace

// ---------------------------------------------------------------------------
// InputShaperParams (upstream class InputShaperParams)
// ---------------------------------------------------------------------------

InputShaperParams::InputShaperParams(char axis, ConfigWrapper& config)
    : axis_(axis)
{
    axisUpper_ = std::string(1, static_cast<char>(
        std::toupper(static_cast<unsigned char>(axis))));
    // shaper_type = config.get('shaper_type', 'mzv')
    const std::string baseType =
        config.getOr("shaper_type", std::string("mzv"))
            .value_or("mzv");
    // self.shaper_type = config.get('shaper_type_' + axis, shaper_type)
    shaperType_ =
        config.getOr("shaper_type_" + std::string(1, axis_), baseType)
            .value_or(baseType);
    const ShaperCfg* sconfig = getShaperCfg(shaperType_);
    if (!sconfig)
        throw ConfigError("Unsupported shaper type: " + shaperType_);
    // damping_ratio_<axis> with upstream default/range
    dampingRatio_ =
        config.getFloatOr("damping_ratio_" + std::string(1, axis_),
                          kDefaultDampingRatio, 0.,
                          sconfig->maxDampingRatio)
            .value_or(kDefaultDampingRatio);
    shaperFreq_ =
        config.getFloatOr("shaper_freq_" + std::string(1, axis_), 0., 0.)
            .value_or(0.);
    // Validate input shaper (upstream self.get_shaper(error=config.error))
    try {
        computeShaper(shaperType_, shaperFreq_, dampingRatio_);
    } catch (const ShaperError& e) {
        throw ConfigError("Failed to initialize shaper: " +
                          std::string(e.what()));
    }
}

ShaperDef InputShaperParams::computeShaper(const std::string& type,
                                           double freq,
                                           double damping) const
{
    // Upstream get_shaper: `if not self.shaper_freq` uses the *member*
    // frequency (positional args are ignored for this check).
    if (!shaperFreq_)
        return getNoneShaper();
    // Python `or` semantics: empty/0/None arguments fall back to members.
    const std::string& effType =
        (!type.empty() ? type : shaperType_);
    const double effFreq = (freq != 0. ? freq : shaperFreq_);
    const double effDamping = (damping != 0. ? damping : dampingRatio_);
    ShaperDef def = initShaper(effType, effFreq, effDamping);
    if (def.A.empty())
        throw ShaperError("Unsupported shaper type: " + effType);
    return def;
}

std::tuple<int, std::vector<double>, std::vector<double>>
InputShaperParams::getShaper(std::optional<std::string> shaperType,
                             std::optional<double> shaperFreq,
                             std::optional<double> dampingRatio) const
{
    // Python `or` on the optional arguments: None -> member default.
    const std::string type =
        (shaperType && !shaperType->empty()) ? *shaperType : "";
    const double freq = shaperFreq.value_or(0.);
    const double damping = dampingRatio.value_or(0.);
    ShaperDef def = computeShaper(type, freq, damping);
    return {static_cast<int>(def.A.size()), def.A, def.T};
}

void InputShaperParams::update(GcodeCommand& gcmd)
{
    // shaper_type = gcmd.get('SHAPER_TYPE', None)
    std::string shaperType;
    if (const std::string* raw = gcmd.params().find("SHAPER_TYPE"))
        shaperType = *raw;
    else {
        // gcmd.get('SHAPER_TYPE_' + axis.upper(), self.shaper_type)
        const std::string key = "SHAPER_TYPE_" + axisUpper_;
        if (const std::string* raw = gcmd.params().find(key))
            shaperType = *raw;
        else
            shaperType = shaperType_;
    }
    shaperType = toLower(shaperType);
    const ShaperCfg* sconfig = getShaperCfg(shaperType);
    if (!sconfig)
        gcmdError(gcmd, "Unsupported shaper type: " + shaperType);
    const double dampingRatio = gcmd.getFloat(
        "DAMPING_RATIO_" + axisUpper_, dampingRatio_, 0., std::nullopt);
    if (dampingRatio > sconfig->maxDampingRatio)
        gcmdError(gcmd,
                  std::format(
                      "Too high value of damping_ratio=%.3f for shaper %s"
                      " on axis %c",
                      dampingRatio, shaperType, axis_));
    const double shaperFreq = gcmd.getFloat(
        "SHAPER_FREQ_" + axisUpper_, shaperFreq_, 0., std::nullopt);
    // Validate input shaper (upstream self.get_shaper(..., gcmd.error))
    try {
        computeShaper(shaperType, shaperFreq, dampingRatio);
    } catch (const ShaperError& e) {
        gcmdError(gcmd, std::string("Failed to initialize shaper: ") +
                             e.what());
    }
    dampingRatio_ = dampingRatio;
    shaperType_ = shaperType;
    shaperFreq_ = shaperFreq;
}

StatusMap InputShaperParams::getStatus() const
{
    StatusMap res;
    res.items["shaper_type"] = statusString(shaperType_);
    res.items["shaper_freq"] =
        statusString(std::format("{:.3f}", shaperFreq_));
    res.items["damping_ratio"] =
        statusString(std::format("{:.6f}", dampingRatio_));
    return res;
}

// ---------------------------------------------------------------------------
// AxisInputShaper (upstream class AxisInputShaper)
// ---------------------------------------------------------------------------

bool AxisInputShaper::setShaperKinematics(
    motion::InputShaperKinematics* sk)
{
    const int status = motion::inputShaperSetShaperParams(
        sk, axis_, n_, n_ ? A_.data() : nullptr, n_ ? T_.data() : nullptr);
    const bool success = status == 0;
    if (!success) {
        disableShaping();
        motion::inputShaperSetShaperParams(
            sk, axis_, n_, n_ ? A_.data() : nullptr,
            n_ ? T_.data() : nullptr);
    }
    return success;
}

void AxisInputShaper::disableShaping()
{
    if (!saved_ && n_) {
        saved_ = SavedShaper{n_, A_, T_};
    }
    n_ = 0;
    A_.clear();
    T_.clear();
}

void AxisInputShaper::enableShaping()
{
    if (!saved_)
        // Input shaper was not disabled
        return;
    n_ = saved_->n;
    A_ = saved_->A;
    T_ = saved_->T;
    saved_.reset();
}

void AxisInputShaper::report(GcodeCommand& gcmd) const
{
    // Upstream iterates params.get_status() — an OrderedDict in the
    // fixed order shaper_type, shaper_freq, damping_ratio.  StatusMap
    // is a sorted std::map, so emit the upstream order explicitly.
    static const char* kKeyOrder[] = {"shaper_type", "shaper_freq",
                                      "damping_ratio"};
    const StatusMap st = params_.getStatus();
    std::string info;
    bool first = true;
    for (const char* key : kKeyOrder) {
        auto it = st.items.find(key);
        if (it == st.items.end())
            continue;
        if (!first)
            info += ' ';
        first = false;
        info += std::string(key) + "_" + axis_ + ":" +
                asStatusString(it->second);
    }
    gcmd.responder()->respondInfo(info);
}

// ---------------------------------------------------------------------------
// InputShaper (upstream class InputShaper)
// ---------------------------------------------------------------------------

InputShaper::InputShaper(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , shapers_{AxisInputShaper{'x', config}, AxisInputShaper{'y', config},
               AxisInputShaper{'z', config}}
{
    printer_->registerEventHandler("klippy:connect",
                                   [this](const EventArgs&) {
                                       connect();
                                       return StatusValue{};
                                   });
    printer_->registerEventHandler("dual_carriage:update_kinematics",
                                   [this](const EventArgs&) {
                                       updateKinematics();
                                       return StatusValue{};
                                   });
    // Register gcode commands
    auto gcode = std::dynamic_pointer_cast<GcodeDispatch>(
        printer_->lookupObject("gcode", nullptr));
    if (gcode)
        gcode->registerCommand(
            "SET_INPUT_SHAPER",
            [this](GcodeCommand& g) { cmdSetInputShaper(g); }, false,
            "Set cartesian parameters for input shaper");
}

// No destructor: the InputShaperKinematics wrappers (and the original
// kinematics they own) are owned by the MCUStepper objects via their
// StepperKinematics deleter — upstream likewise never frees them.

void InputShaper::connect()
{
    // Upstream lookup_object('toolhead') — config_error when absent,
    // internal error on a wrong-typed object.
    auto* th = dynamic_cast<ToolHead*>(
        printer_->lookupObject("toolhead").get());
    if (!th)
        throw ConfigError("toolhead object has unexpected type");
    toolhead_ = th;
    // Upstream lookup_object('dual_carriage', None): dual_carriage
    // exists in master (IDEXModes/GenericCartesianKinematics), so this
    // check is live — any enabled shaper section is a config error.
    if (auto dc = printer_->lookupObject("dual_carriage", nullptr)) {
        for (const auto& shaper : shapers_)
            if (shaper.isEnabled())
                throw ConfigError(
                    "Input shaper parameters cannot be configured via"
                    " [input_shaper] section with dual_carriage(s) "
                    "enabled. Refer to Klipper documentation on how "
                    "to configure input shaper for dual_carriage(s).");
        (void)dc;
        return;
    }
    // Configure initial values
    updateInputShaping(/*throwCommandError=*/false);
}

motion::InputShaperKinematics* InputShaper::getInputShaperStepperKinematics(
    MCUStepper* stepper)
{
    // Lookup stepper kinematics
    motion::StepperKinematics* sk = stepper->getStepperKinematics();
    for (auto* isSk : inputShaperStepperKinematics_)
        if (isSk == sk)
            return isSk;
    motion::InputShaperKinematics* isSk = motion::inputShaperAlloc();
    auto old = stepper->setStepperKinematics(isSk, motion::inputShaperFree);
    if (motion::inputShaperSetSk(isSk, old.sk, old.freeFn) < 0) {
        stepper->setStepperKinematics(old.sk, old.freeFn);
        motion::inputShaperFree(isSk);
        return nullptr;
    }
    inputShaperStepperKinematics_.push_back(isSk);
    return isSk;
}

void InputShaper::updateKinematics()
{
    if (!toolhead_)
        // Klipper initialization is not yet completed
        return;
    toolhead_->flushStepGeneration();
    if (tetherBackendOf(toolhead_))
        // The executor backend convolves the continuous trajectory
        // itself; stepper kinematics keep their native projection.
        return;
    Kinematics* kin = toolhead_->getKinematics();
    for (MCUStepper* s : kin->getSteppers()) {
        if (!s->getTrapq())
            continue;
        motion::InputShaperKinematics* isSk =
            getInputShaperStepperKinematics(s);
        if (!isSk)
            continue;
        motion::inputShaperUpdateSk(isSk);
    }
    if (auto mq = printer_->lookupObject("motion_queuing", nullptr))
        if (auto* motionQueuing =
                dynamic_cast<motion::MotionQueuing*>(mq.get()))
            motionQueuing->checkStepGenerationScanWindows();
}

void InputShaper::updateInputShaping(bool throwCommandError)
{
    // Unreachable once klippy:connect succeeded (connect() now raises
    // ConfigError on a missing toolhead); upstream would AttributeError
    // here, so keep the internal-error class.
    if (!toolhead_)
        throw ConfigError("input_shaper is not connected to a toolhead");
    toolhead_->flushStepGeneration();
    std::vector<AxisInputShaper*> failedShapers;
    if (auto* tb = tetherBackendOf(toolhead_)) {
        static constexpr char kAxes[3] = {'x', 'y', 'z'};
        for (size_t i = 0; i < shapers_.size(); ++i) {
            auto& shaper = shapers_[i];
            auto [n, A, T] = shaper.getShaper();
            if (!tb->setInputShaperParams(kAxes[i], n, A.data(),
                                          T.data()) &&
                std::find(failedShapers.begin(), failedShapers.end(),
                          &shaper) == failedShapers.end())
                failedShapers.push_back(&shaper);
        }
        if (auto mq = printer_->lookupObject("motion_queuing", nullptr))
            if (auto* motionQueuing =
                    dynamic_cast<motion::MotionQueuing*>(mq.get()))
                motionQueuing->checkStepGenerationScanWindows();
        if (!failedShapers.empty()) {
            std::string names;
            bool first = true;
            for (const auto* sf : failedShapers) {
                if (!first)
                    names += ", ";
                first = false;
                names += sf->getName();
            }
            const std::string msg =
                "Failed to configure shaper(s) " + names +
                " with given parameters";
            if (throwCommandError)
                throw CommandError(msg);
            throw ConfigError(msg);
        }
        return;
    }
    Kinematics* kin = toolhead_->getKinematics();
    for (MCUStepper* s : kin->getSteppers()) {
        if (!s->getTrapq())
            continue;
        motion::InputShaperKinematics* isSk =
            getInputShaperStepperKinematics(s);
        if (!isSk)
            continue;
        for (auto& shaper : shapers_) {
            if (std::find(failedShapers.begin(), failedShapers.end(),
                          &shaper) != failedShapers.end())
                continue;
            if (!shaper.setShaperKinematics(isSk))
                failedShapers.push_back(&shaper);
        }
    }
    if (auto mq = printer_->lookupObject("motion_queuing", nullptr))
        if (auto* motionQueuing =
                dynamic_cast<motion::MotionQueuing*>(mq.get()))
            motionQueuing->checkStepGenerationScanWindows();
    if (!failedShapers.empty()) {
        std::string names;
        bool first = true;
        for (const auto* s : failedShapers) {
            if (!first)
                names += ", ";
            first = false;
            names += s->getName();
        }
        const std::string msg =
            "Failed to configure shaper(s) " + names +
            " with given parameters";
        if (throwCommandError)
            throw CommandError(msg);
        throw ConfigError(msg);
    }
}

void InputShaper::disableShaping()
{
    for (auto& shaper : shapers_)
        shaper.disableShaping();
    // Upstream _update_input_shaping() defaults to printer.command_error.
    updateInputShaping(/*throwCommandError=*/true);
}

void InputShaper::enableShaping()
{
    for (auto& shaper : shapers_)
        shaper.enableShaping();
    updateInputShaping(/*throwCommandError=*/true);
}

void InputShaper::cmdSetInputShaper(GcodeCommand& gcmd)
{
    if (!gcmd.params().empty()) {
        for (auto& shaper : shapers_)
            shaper.update(gcmd);
        updateInputShaping(/*throwCommandError=*/true);
    }
    for (size_t ind = 0; ind < shapers_.size(); ++ind) {
        // Upstream: `if ind < 2 or shaper.is_enabled()` — z reported only
        // when enabled.
        if (ind < 2 || shapers_[ind].isEnabled())
            shapers_[ind].report(gcmd);
    }
}

void registerInputShaperModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "input_shaper", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<InputShaper>(config);
        });
}

} // namespace tether::klipper::host
