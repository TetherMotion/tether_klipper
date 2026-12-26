// KLIPPY-033 — host port of klippy/kinematics/extruder.py
//
// Copyright (C) 2025 Tether contributors
// Upstream: Klipper ce7002bedf37e938bb483572949f3703ac6476cb
// (C) 2016-2025 Kevin O'Connor <kevin@koconnor.net>, GNU GPLv3

#include "tether/klipper/host/Extruder.hpp"

#include <cctype>
#include <cmath>
#include <format>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterStepper.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"

namespace tether::klipper::host {
namespace {

ToolHead* lookupToolHead(Printer* printer)
{
    // Upstream lookup_object raises when the object is missing; a
    // wrong-typed object is an internal error upstream (AttributeError).
    auto* th = dynamic_cast<ToolHead*>(
        printer->lookupObject("toolhead").get());
    if (!th)
        throw ConfigError("toolhead object has unexpected type");
    return th;
}

GcodeDispatch* lookupGcode(Printer* printer)
{
    auto* g = dynamic_cast<GcodeDispatch*>(
        printer->lookupObject("gcode").get());
    if (!g)
        throw ConfigError("gcode object has unexpected type");
    return g;
}

motion::MotionQueuing* lookupMotionQueuing(Printer* printer)
{
    auto* mq = dynamic_cast<motion::MotionQueuing*>(
        printer->lookupObject("motion_queuing").get());
    if (!mq)
        throw ConfigError("motion_queuing object has unexpected type");
    return mq;
}

#if TETHER_ENABLE_PRESSURE_ADVANCE
std::string lowerCopy(std::string v)
{
    for (char& c : v)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return v;
}

motion::ExtrusionCompensationModel parseCompensationModel(
    const std::string& value)
{
    using motion::ExtrusionCompensationModel;
    const std::string model = lowerCopy(value);
    if (model == "linear")
        return ExtrusionCompensationModel::Linear;
    if (model == "power_law")
        return ExtrusionCompensationModel::PowerLaw;
    if (model == "cross_wlf")
        return ExtrusionCompensationModel::CrossWlf;
    if (model == "lti_deconv")
        return ExtrusionCompensationModel::LTIDeconv;
    throw ConfigError(
        "Invalid pressure_advance_model '" + value +
        "' (expected linear|power_law|cross_wlf|lti_deconv)");
}

const char* compensationModelName(motion::ExtrusionCompensationModel model)
{
    using motion::ExtrusionCompensationModel;
    switch (model) {
    case ExtrusionCompensationModel::Linear:
        return "linear";
    case ExtrusionCompensationModel::PowerLaw:
        return "power_law";
    case ExtrusionCompensationModel::CrossWlf:
        return "cross_wlf";
    case ExtrusionCompensationModel::LTIDeconv:
        return "lti_deconv";
    }
    return "linear";
}

motion::PressureAdvanceConfig parsePressureAdvanceConfig(
    ConfigWrapper& config, double linearPa, double smoothTime)
{
    motion::PressureAdvanceConfig pa;
    pa.enabled = true;
    pa.pressureAdvance = linearPa;
    pa.smoothTime = smoothTime;
    pa.extruderAxis = 3;
    pa.filamentDiameterMm =
        config.getFloatOr("filament_diameter", 1.75,
                          std::nullopt, std::nullopt, 0.)
            .value_or(1.75);
    pa.nozzleDiameterMm =
        config.getFloatOr("nozzle_diameter", 0.4,
                          std::nullopt, std::nullopt, 0.)
            .value_or(0.4);
    pa.nozzleLengthMm =
        config.getFloatOr("cross_wlf_nozzle_length", 10.0,
                          std::nullopt, std::nullopt, 0.)
            .value_or(10.0);

    const std::string modelValue =
        config.getOr("pressure_advance_model",
                     std::optional<std::string>{"linear"})
            .value_or("linear");
    try {
        pa.model = parseCompensationModel(modelValue);
    } catch (const ConfigError& e) {
        throw ConfigError(e.what() + std::string(" in section '") +
                          config.getName() + "'");
    }

    pa.powerLawBaseGain =
        config.getFloatOr("pa_consistency", 0.0, 0.0).value_or(0.0);
    pa.flowIndex =
        config.getFloatOr("pa_flow_index", 1.0,
                          std::nullopt, std::nullopt, 0.)
            .value_or(1.0);
    pa.maxCompensation =
        config.getFloatOr("pa_max_compensation", 0.5, 0.0)
            .value_or(0.5);

    auto& rheology = pa.crossWlfRheology;
    rheology.tauStar =
        config.getFloatOr("cross_wlf_tau_star", 1.0e5,
                          std::nullopt, std::nullopt, 0.)
            .value_or(1.0e5);
    rheology.flowIndex =
        config.getFloatOr("cross_wlf_flow_index", 0.4,
                          std::nullopt, std::nullopt, 0., 1.)
            .value_or(0.4);
    rheology.wlfC1 =
        config.getFloatOr("cross_wlf_c1", 17.44,
                          std::nullopt, std::nullopt, 0.)
            .value_or(17.44);
    rheology.wlfC2 =
        config.getFloatOr("cross_wlf_c2", 51.6,
                          std::nullopt, std::nullopt, 0.)
            .value_or(51.6);
    rheology.refTempC =
        config.getFloatOr("cross_wlf_ref_temp", 200.0)
            .value_or(200.0);
    rheology.zeroShearViscosityRef =
        config.getFloatOr("cross_wlf_zero_shear_viscosity", 1000.0,
                          std::nullopt, std::nullopt, 0.)
            .value_or(1000.0);
    pa.crossWlfCompressibilityOverArea =
        config.getFloatOr("cross_wlf_compressibility_over_area", 0.0,
                          0.0)
            .value_or(0.0);
    pa.meltTempC =
        config.getFloatOr("cross_wlf_melt_temp", pa.meltTempC)
            .value_or(pa.meltTempC);

    // --- LTI deconvolution parameters (ticket #74) ---
    // The model selector itself enforces mutual exclusion with the PA
    // models: exactly one compensation algorithm is active at a time.
    if (pa.model == motion::ExtrusionCompensationModel::LTIDeconv) {
        pa.deconvDt =
            config.getFloatOr("deconv_dt", std::nullopt,
                              std::nullopt, std::nullopt, 0.)
                .value_or(0.);
        pa.deconvLambda =
            config.getFloatOr("deconv_lambda", 1e-6, 0.)
                .value_or(1e-6);
        const std::string irSpec =
            config.getOr("deconv_impulse_response",
                         std::optional<std::string>{""})
                .value_or("");
        if (pa.deconvDt <= 0.)
            throw ConfigError(
                "deconv_dt must be positive when "
                "pressure_advance_model=lti_deconv in section '" +
                config.getName() + "'");
        if (irSpec.empty())
            throw ConfigError(
                "deconv_impulse_response is required when "
                "pressure_advance_model=lti_deconv in section '" +
                config.getName() + "'");
        // Comma/whitespace-separated coefficient list.
        std::string spec = irSpec;
        for (char& c : spec)
            if (c == ',')
                c = ' ';
        std::istringstream iss(spec);
        double coeff = 0.;
        while (iss >> coeff)
            pa.deconvImpulseResponse.push_back(coeff);
        if (pa.deconvImpulseResponse.empty())
            throw ConfigError(
                "deconv_impulse_response has no coefficients in "
                "section '" +
                config.getName() + "'");
        if (!motion::computeDeconvTaps(pa))
            throw ConfigError(
                "deconv_impulse_response is degenerate (zero DC gain "
                "or empty inverse filter) in section '" +
                config.getName() + "'");
    }

    const std::string lutPath =
        config.getOr("cross_wlf_lut_path", std::optional<std::string>{""})
            .value_or("");
    if (!lutPath.empty())
        throw ConfigError(
            "cross_wlf_lut_path is not supported by the klippy host yet; "
            "omit it to build the LUT from the cross_wlf_* rheology keys");

    motion::ensurePressureAdvanceLut(pa);
    return pa;
}

bool compensationTimingActive(const motion::PressureAdvanceConfig& pa)
{
    if (!pa.enabled)
        return false;
    using motion::ExtrusionCompensationModel;
    switch (pa.model) {
    case ExtrusionCompensationModel::Linear:
        return pa.pressureAdvance > 0.;
    case ExtrusionCompensationModel::PowerLaw:
        return pa.powerLawBaseGain > 0. && pa.flowIndex > 0. &&
               pa.maxCompensation > 0.;
    case ExtrusionCompensationModel::CrossWlf:
        return pa.crossWlfCompressibilityOverArea > 0. &&
               pa.maxCompensation > 0.;
    case ExtrusionCompensationModel::LTIDeconv:
        return !pa.deconvTaps.empty();
    }
    return false;
}
#endif

} // namespace

// ---------------------------------------------------------------------------
// ExtruderStepper (upstream kinematics.extruder.ExtruderStepper)
// ---------------------------------------------------------------------------

ExtruderStepper::ExtruderStepper(ConfigWrapper& config)
{
    printer_ = config.getPrinter();
    {
        // upstream config.get_name().split()[-1] — last
        // whitespace-delimited token (Python split() treats any run of
        // whitespace as one separator and ignores leading whitespace).
        const std::string& full = config.getName();
        const auto isWs = [](char c) {
            return c == ' ' || c == '\t' || c == '\n' || c == '\r'
                   || c == '\v' || c == '\f';
        };
        size_t end = full.size();
        while (end > 0 && isWs(full[end - 1]))
            --end;
        size_t start = end;
        while (start > 0 && !isWs(full[start - 1]))
            --start;
        name_ = full.substr(start, end - start);
    }
    configPa_ = config.getFloatOr("pressure_advance", 0., 0.)
                    .value_or(0.);
    configSmoothTime_ = config.getFloatOr(
        "pressure_advance_smooth_time", 0.040,
        std::nullopt, 0.200, 0.).value_or(0.040);
#if TETHER_ENABLE_PRESSURE_ADVANCE
    configPaConfig_ = parsePressureAdvanceConfig(
        config, configPa_, configSmoothTime_);
#endif

    // Setup stepper
    stepper_ = PrinterStepper(config);
    skExtruder_ = motion::extruderStepperAlloc();
    {
        auto old = stepper_->setStepperKinematics(skExtruder_,
                                                  motion::extruderStepperFree);
        if (old.sk && old.freeFn)
            old.freeFn(old.sk);
    }

    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) {
            handleConnect();
            return statusNull();
        });

    // Register commands
    auto* gcode = lookupGcode(printer_);
    if (name_ == "extruder") {
        gcode->registerMuxCommand(
            "SET_PRESSURE_ADVANCE", "EXTRUDER", std::nullopt,
            [this](GcodeCommand& gcmd) { cmdDefaultSetPressureAdvance(gcmd); },
            "Set pressure advance parameters");
    }
    gcode->registerMuxCommand(
        "SET_PRESSURE_ADVANCE", "EXTRUDER", name_,
        [this](GcodeCommand& gcmd) { cmdSetPressureAdvance(gcmd); },
        "Set pressure advance parameters");
    gcode->registerMuxCommand(
        "SET_EXTRUDER_ROTATION_DISTANCE", "EXTRUDER", name_,
        [this](GcodeCommand& gcmd) { cmdSetERotationDistance(gcmd); },
        "Set extruder rotation distance");
    gcode->registerMuxCommand(
        "SYNC_EXTRUDER_MOTION", "EXTRUDER", name_,
        [this](GcodeCommand& gcmd) { cmdSyncExtruderMotion(gcmd); },
        "Set extruder stepper motion queue");
}

ExtruderStepper::~ExtruderStepper() = default;

void ExtruderStepper::handleConnect()
{
#if TETHER_ENABLE_PRESSURE_ADVANCE
    setPressureAdvanceConfig(configPaConfig_);
#else
    setPressureAdvance(configPa_, configSmoothTime_);
#endif
}

StatusMap ExtruderStepper::getStatus(double eventtime)
{
    (void)eventtime;
    StatusMap res;
    res.items["pressure_advance"] = statusDouble(pressureAdvance_);
    res.items["smooth_time"] = statusDouble(pressureAdvanceSmoothTime_);
#if TETHER_ENABLE_PRESSURE_ADVANCE
    res.items["model"] = statusString(compensationModelName(paConfig_.model));
#endif
    if (hasMotionQueue_)
        res.items["motion_queue"] = statusString(motionQueue_);
    else
        res.items["motion_queue"] = statusNull();
    return res;
}

double ExtruderStepper::findPastPosition(double printTime)
{
    int64_t mcuPos = stepper_->getPastMcuPosition(printTime);
    return stepper_->mcuToCommandedPosition(mcuPos);
}

void ExtruderStepper::syncToExtruder(const std::string& extruderName)
{
    ToolHead* toolhead = lookupToolHead(printer_);
    toolhead->flushStepGeneration();
    motion::MotionQueuing* motionQueuing = lookupMotionQueuing(printer_);
    if (extruderName.empty()) {
        stepper_->setTrapq(nullptr);
        hasMotionQueue_ = false;
        motionQueue_.clear();
        motionQueuing->checkStepGenerationScanWindows();
        return;
    }
    auto obj = printer_->lookupObject(extruderName, nullptr);
    auto* extruder = dynamic_cast<PrinterExtruder*>(obj.get());
    if (extruder == nullptr)
        throw CommandError("'" + extruderName
                           + "' is not a valid extruder.");
    stepper_->setPosition(extruder->getLastPosition(), 0., 0.);
    stepper_->setTrapq(extruder->getTrapq());
    motionQueue_ = extruderName;
    hasMotionQueue_ = true;
    motionQueuing->checkStepGenerationScanWindows();
}

#if TETHER_ENABLE_PRESSURE_ADVANCE
void ExtruderStepper::setPressureAdvanceConfig(
    const motion::PressureAdvanceConfig& config)
{
    motion::PressureAdvanceConfig next = config;
    motion::ensurePressureAdvanceLut(next);

    ToolHead* toolhead = lookupToolHead(printer_);
    const bool hasWindowedBackend = toolhead->motionBackend() != nullptr;
    if (next.enabled &&
        next.model != motion::ExtrusionCompensationModel::Linear &&
        compensationTimingActive(next) && !hasWindowedBackend) {
        throw CommandError(
            "Non-linear pressure advance requires motion_executor=tether");
    }
    // Deconvolution coefficients are machine-identification data, not
    // runtime-tunable scalars: they exist only when configured. Never
    // silently accept a model request whose compensation would be
    // inert.
    if (next.enabled &&
        next.model == motion::ExtrusionCompensationModel::LTIDeconv &&
        next.deconvTaps.empty())
        throw CommandError(
            "pressure_advance_model=lti_deconv requires "
            "deconv_impulse_response and deconv_dt in the extruder "
            "configuration");

    const double oldSmoothTime =
        compensationTimingActive(paConfig_) ? paConfig_.smoothTime : 0.;
    const double newSmoothTime =
        compensationTimingActive(next) ? next.smoothTime : 0.;
    const bool backendConfigChange =
        hasWindowedBackend &&
        !motion::samePressureAdvanceConfig(next, paConfig_);
    // The trapq kinematics only understand linear PA. Non-linear models
    // still install the smoothing half-window (for scan margins), but a
    // zero linear coefficient; the tether backend applies their actual
    // position law through its own step source.
    const double trapqAdvance =
        next.enabled &&
                next.model == motion::ExtrusionCompensationModel::Linear
            ? next.pressureAdvance
            : 0.;

    if (newSmoothTime != oldSmoothTime || backendConfigChange) {
        // Smooth-time changes need a full kinematic flush. Windowed
        // backends capture the whole compensation configuration per
        // emitted segment, so model/coefficient/law changes must not
        // retime already queued motion either.
        toolhead->flushStepGeneration();
        motion::MotionQueuing* motionQueuing = lookupMotionQueuing(printer_);
        motionQueuing->flushAllStepsSync();
        motion::extruderSetPressureAdvance(skExtruder_, 0., trapqAdvance,
                                           newSmoothTime);
        motionQueuing->checkStepGenerationScanWindows();
    } else {
        toolhead->registerLookaheadCallback(
            [this, trapqAdvance, newSmoothTime](double printTime) {
                motion::extruderSetPressureAdvance(
                    skExtruder_, printTime, trapqAdvance, newSmoothTime);
            });
    }
    paConfig_ = std::move(next);
    pressureAdvance_ = paConfig_.pressureAdvance;
    pressureAdvanceSmoothTime_ = paConfig_.smoothTime;
}

void ExtruderStepper::setPressureAdvance(double pressureAdvance,
                                         double smoothTime)
{
    motion::PressureAdvanceConfig next = paConfig_;
    next.enabled = true;
    next.pressureAdvance = pressureAdvance;
    next.smoothTime = smoothTime;
    setPressureAdvanceConfig(next);
}
#else
void ExtruderStepper::setPressureAdvance(double pressureAdvance,
                                         double smoothTime)
{
    double oldSmoothTime = pressureAdvance_ ? pressureAdvanceSmoothTime_
                                            : 0.;
    double newSmoothTime = pressureAdvance ? smoothTime : 0.;
    ToolHead* toolhead = lookupToolHead(printer_);
    const bool backendCoefficientChange =
        pressureAdvance != pressureAdvance_ &&
        toolhead->motionBackend() != nullptr;
    if (newSmoothTime != oldSmoothTime || backendCoefficientChange) {
        // Smooth-time changes need a full kinematic flush. Windowed
        // backends capture the coefficient per emitted segment, so their
        // coefficient changes must not retime already queued motion either.
        toolhead->flushStepGeneration();
        motion::MotionQueuing* motionQueuing = lookupMotionQueuing(printer_);
        motionQueuing->flushAllStepsSync();
        motion::extruderSetPressureAdvance(skExtruder_, 0., pressureAdvance,
                                           newSmoothTime);
        motionQueuing->checkStepGenerationScanWindows();
    } else {
        toolhead->registerLookaheadCallback(
            [this, pressureAdvance, newSmoothTime](double printTime) {
                motion::extruderSetPressureAdvance(
                    skExtruder_, printTime, pressureAdvance, newSmoothTime);
            });
    }
    pressureAdvance_ = pressureAdvance;
    pressureAdvanceSmoothTime_ = smoothTime;
}
#endif

void ExtruderStepper::cmdDefaultSetPressureAdvance(GcodeCommand& gcmd)
{
    ToolHead* toolhead = lookupToolHead(printer_);
    // Upstream accesses extruder.extruder_stepper unconditionally —
    // a DummyExtruder (or any non-extruder axis) raises AttributeError,
    // an internal error rather than a command error.
    auto* extruder = dynamic_cast<PrinterExtruder*>(
        toolhead->getExtruder());
    if (extruder == nullptr)
        throw ConfigError("Active extruder does not have a stepper");
    if (extruder->extruderStepper() == nullptr)
        throw CommandError("Active extruder does not have a stepper");
    ExtruderStepper* es = extruder->extruderStepper();
    if (es->stepper()->getTrapq() != extruder->getTrapq())
        throw CommandError("Unable to infer active extruder stepper");
    es->cmdSetPressureAdvance(gcmd);
}

void ExtruderStepper::cmdSetPressureAdvance(GcodeCommand& gcmd)
{
#if TETHER_ENABLE_PRESSURE_ADVANCE
    motion::PressureAdvanceConfig next = paConfig_;
    next.enabled = true;
    next.pressureAdvance = gcmd.getFloat(
        "ADVANCE", pressureAdvance_, 0.);
    next.smoothTime = gcmd.getFloat(
        "SMOOTH_TIME", pressureAdvanceSmoothTime_, 0., 0.200);
    if (gcmd.params().find("MODEL") != nullptr) {
        try {
            next.model = parseCompensationModel(gcmd.get("MODEL"));
        } catch (const ConfigError& e) {
            throw CommandError(e.what());
        }
    }
    next.flowIndex = gcmd.getFloat("FLOW_INDEX", next.flowIndex, 0.);
    next.powerLawBaseGain =
        gcmd.getFloat("CONSISTENCY", next.powerLawBaseGain, 0.);
    setPressureAdvanceConfig(next);
    const double pressureAdvance = next.pressureAdvance;
    const double smoothTime = next.smoothTime;
#else
    double pressureAdvance = gcmd.getFloat(
        "ADVANCE", pressureAdvance_, 0.);
    double smoothTime = gcmd.getFloat(
        "SMOOTH_TIME", pressureAdvanceSmoothTime_, 0., 0.200);
    setPressureAdvance(pressureAdvance, smoothTime);
#endif
    std::string msg = std::format(
        "pressure_advance: {:.6f}\npressure_advance_smooth_time: {:.6f}",
        pressureAdvance, smoothTime);
#if TETHER_ENABLE_PRESSURE_ADVANCE
    if (paConfig_.model != motion::ExtrusionCompensationModel::Linear ||
        gcmd.params().find("MODEL") != nullptr) {
        msg += std::format("\npressure_advance_model: {}",
                           compensationModelName(paConfig_.model));
    }
#endif
    printer_->setRolloverInfo(name_, name_ + ": " + msg);
    gcmd.responder()->respondInfo(msg, false);
}

void ExtruderStepper::cmdSetERotationDistance(GcodeCommand& gcmd)
{
    double rotationDist = 0.;
    if (gcmd.params().find("DISTANCE") != nullptr) {
        rotationDist = gcmd.getFloat("DISTANCE");
        if (rotationDist == 0.)
            throw CommandError("Rotation distance can not be zero");
        auto [invertDir, origInvertDir] = stepper_->getDirInverted();
        (void)invertDir;
        bool nextInvertDir = origInvertDir;
        if (rotationDist < 0.) {
            nextInvertDir = !origInvertDir;
            rotationDist = -rotationDist;
        }
        ToolHead* toolhead = lookupToolHead(printer_);
        toolhead->flushStepGeneration();
        stepper_->setRotationDistance(rotationDist);
        stepper_->setDirInverted(nextInvertDir);
    } else {
        auto rd = stepper_->getRotationDistance();
        rotationDist = rd.first;
    }
    auto [invertDir, origInvertDir] = stepper_->getDirInverted();
    if (invertDir != origInvertDir)
        rotationDist = -rotationDist;
    gcmd.responder()->respondInfo(
        std::format("Extruder '{}' rotation distance set to {:.6f}",
                    name_, rotationDist));
}

void ExtruderStepper::cmdSyncExtruderMotion(GcodeCommand& gcmd)
{
    std::string ename = gcmd.get("MOTION_QUEUE");
    syncToExtruder(ename);
    gcmd.responder()->respondInfo(
        std::format("Extruder '{}' now syncing with '{}'", name_, ename));
}

// ---------------------------------------------------------------------------
// PrinterExtruderStepper (upstream extras/extruder_stepper.py)
// ---------------------------------------------------------------------------

PrinterExtruderStepper::PrinterExtruderStepper(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
    , printer_(config.getPrinter())
    , extruderStepper_(config)
    , extruderName_(config.get("extruder"))
{
    printer_->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) {
            handleConnect();
            return statusNull();
        });
}

void PrinterExtruderStepper::handleConnect()
{
    extruderStepper_.syncToExtruder(extruderName_);
}

StatusMap PrinterExtruderStepper::getStatus(double eventtime)
{
    return extruderStepper_.getStatus(eventtime);
}

double PrinterExtruderStepper::findPastPosition(double printTime)
{
    return extruderStepper_.findPastPosition(printTime);
}

// ---------------------------------------------------------------------------
// PrinterExtruder (upstream kinematics.extruder.PrinterExtruder)
// ---------------------------------------------------------------------------

PrinterExtruder::PrinterExtruder(ConfigWrapper& config, int extruderNum)
{
    printer_ = config.getPrinter();
    name_ = config.getName();
    extruderNum_ = extruderNum;
    lastPosition_ = 0.;

    // Setup hotend heater
    auto pheatersObj = printer_->loadObject(config, "heaters");
    pheaters_ = dynamic_cast<PrinterHeaters*>(pheatersObj.get());
    std::string gcodeId = std::format("T{}", extruderNum);
    // PrinterHeaters keeps shared ownership in heaters_; the raw pointer
    // mirrors upstream's self.heater reference.
    heater_ = pheaters_->setupHeater(config, gcodeId).get();

    // Setup kinematic checks
    nozzleDiameter_ =
        config.getFloat("nozzle_diameter", std::nullopt, std::nullopt,
                        0.);
    double filamentDiameter =
        config.getFloat("filament_diameter", nozzleDiameter_);
    filamentArea_ = M_PI * std::pow(filamentDiameter * .5, 2);
    double defMaxCrossSection = 4. * nozzleDiameter_ * nozzleDiameter_;
    double defMaxExtrudeRatio = defMaxCrossSection / filamentArea_;
    double maxCrossSection =
        config.getFloatOr("max_extrude_cross_section", defMaxCrossSection,
                          std::nullopt, std::nullopt, 0.)
            .value_or(defMaxCrossSection);
    maxExtrudeRatio_ = maxCrossSection / filamentArea_;
    printer_->log(std::format("Extruder max_extrude_ratio={:.6f}",
                              maxExtrudeRatio_));

    ToolHead* toolhead = lookupToolHead(printer_);
    auto [maxVelocity, maxAccel] = toolhead->getMaxVelocity();
    maxEVelocity_ = config.getFloatOr(
        "max_extrude_only_velocity", maxVelocity * defMaxExtrudeRatio,
        std::nullopt, std::nullopt, 0.)
                        .value_or(maxVelocity * defMaxExtrudeRatio);
    maxEAccel_ = config.getFloatOr(
        "max_extrude_only_accel", maxAccel * defMaxExtrudeRatio,
        std::nullopt, std::nullopt, 0.)
                     .value_or(maxAccel * defMaxExtrudeRatio);
    maxEDist_ = config.getFloatOr(
        "max_extrude_only_distance", 50., 0.).value_or(50.);
    instantCornerV_ = config.getFloatOr(
        "instantaneous_corner_velocity", 1., 0.).value_or(1.);

    // Setup extruder trapq (trapezoidal motion queue)
    auto mqObj = printer_->loadObject(config, "motion_queuing");
    motionQueuing_ = dynamic_cast<motion::MotionQueuing*>(mqObj.get());
    trapq_ = motionQueuing_->allocateTrapq();

    // Setup extruder stepper
    if (config.getOr("step_pin", std::nullopt).has_value()
        || config.getOr("dir_pin", std::nullopt).has_value()
        || config.getOr("rotation_distance", std::nullopt).has_value()) {
        extruderStepper_ = std::make_unique<ExtruderStepper>(config);
        extruderStepper_->stepper()->setTrapq(trapq_);
    }

    // Register commands
    auto* gcode = lookupGcode(printer_);
    if (name_ == "extruder") {
        toolhead->setExtruder(this, 0.);
        gcode->registerCommand(
            "M104",
            [this](GcodeCommand& gcmd) { cmdM104(gcmd); });
        gcode->registerAsyncCommand(
            "M109",
            [this](GcodeCommand& gcmd) { return cmdM109(gcmd); });
    } else {
        // Multi-extrusion (#71): secondary extruders register their
        // permanent extra-axis slot at load. Positions are independent
        // continuous machine coordinates per slot, so registration is
        // order-aligned with extruder numbering and never rebases.
        toolhead->addExtraAxis(this, 0.);
    }
    gcode->registerMuxCommand(
        "ACTIVATE_EXTRUDER", "EXTRUDER", name_,
        [this](GcodeCommand& gcmd) { cmdActivateExtruder(gcmd); },
        "Change the active extruder");
}

StatusMap PrinterExtruder::getStatus(double eventtime)
{
    StatusMap sts = heater_->getStatus(eventtime);
    sts.items["can_extrude"] = statusBool(heater_->canExtrude());
    if (extruderStepper_ != nullptr) {
        for (auto& [k, v] : extruderStepper_->getStatus(eventtime).items)
            sts.items[k] = std::move(v);
    }
    return sts;
}

StatusValue PrinterExtruder::getAxisStatus(double eventtime)
{
    return statusObject(getStatus(eventtime));
}

std::pair<bool, std::string> PrinterExtruder::stats(double eventtime)
{
    return heater_->stats(eventtime);
}

void PrinterExtruder::checkMove(motion::Move& move, size_t axisIndex)
{
    if (!heater_->canExtrude())
        throw CommandError(
            "Extrude below minimum temp\n"
            "See the 'min_extrude_temp' config option for details");
    double axisR = move.axesR.at(axisIndex);
    double axisD = move.axesD.at(axisIndex);
    if ((!move.axesD[0] && !move.axesD[1]) || axisR < 0.) {
        // Extrude only move (or retraction move) - limit accel and velocity
        if (std::abs(axisD) > maxEDist_)
            throw CommandError(std::format(
                "Extrude only move too long ({:.3f}mm vs {:.3f}mm)\n"
                "See the 'max_extrude_only_distance' config"
                " option for details",
                axisD, maxEDist_));
        double invExtrudeR = 1. / std::abs(axisR);
        move.limitSpeed(maxEVelocity_ * invExtrudeR,
                        maxEAccel_ * invExtrudeR);
    } else if (axisR > maxExtrudeRatio_) {
        if (axisD <= nozzleDiameter_ * maxExtrudeRatio_) {
            // Permit extrusion if amount extruded is tiny
            return;
        }
        double area = axisR * filamentArea_;
        printer_->log(std::format(
            "Overextrude: {:.6f} vs {:.6f} (area={:.3f} dist={:.3f})",
            axisR, maxExtrudeRatio_, area, move.moveD));
        throw CommandError(std::format(
            "Move exceeds maximum extrusion ({:.3f}mm^2 vs {:.3f}mm^2)\n"
            "See the 'max_extrude_cross_section' config option for details",
            area, maxExtrudeRatio_ * filamentArea_));
    }
}

double PrinterExtruder::calcJunction(const motion::Move& prevMove,
                                     const motion::Move& move,
                                     size_t axisIndex) const
{
    double diffR = move.axesR.at(axisIndex) - prevMove.axesR.at(axisIndex);
    if (diffR)
        return std::pow(instantCornerV_ / std::abs(diffR), 2);
    return move.maxCruiseV2;
}

void PrinterExtruder::processMove(double printTime, motion::Move& move,
                                  size_t axisIndex)
{
    double axisR = move.axesR.at(axisIndex);
    double accel = move.accel * axisR;
    double startV = move.startV * axisR;
    double cruiseV = move.cruiseV * axisR;
    bool canPressureAdvance = false;
    if (axisR > 0. && (move.axesD[0] || move.axesD[1]))
        canPressureAdvance = true;
    // Queue movement (x is extruder movement, y is pressure advance flag)
    trapq_->append(printTime, move.accelT, move.cruiseT, move.decelT,
                   move.startPos.at(axisIndex), 0., 0.,
                   1., canPressureAdvance ? 1. : 0., 0.,
                   startV, cruiseV, accel);
    lastPosition_ = move.endPos.at(axisIndex);
}

double PrinterExtruder::findPastPosition(double printTime)
{
    if (extruderStepper_ == nullptr)
        return 0.;
    return extruderStepper_->findPastPosition(printTime);
}

PrinterExtruder* PrinterExtruder::selectExtruder(GcodeCommand& gcmd,
                                                double temp)
{
    std::optional<int64_t> index;
    if (gcmd.params().find("T") != nullptr)
        index = gcmd.getInt("T", 0, 0);
    PrinterExtruder* extruder = nullptr;
    if (index.has_value()) {
        std::string section = "extruder";
        if (*index)
            section = std::format("extruder{}", *index);
        auto obj = printer_->lookupObject(section, nullptr);
        extruder = dynamic_cast<PrinterExtruder*>(obj.get());
        if (extruder == nullptr) {
            if (temp <= 0.)
                return nullptr;
            throw CommandError("Extruder not configured");
        }
    } else {
        extruder = dynamic_cast<PrinterExtruder*>(
            lookupToolHead(printer_)->getExtruder());
    }
    if (extruder == nullptr)
        throw CommandError("Extruder not configured");
    return extruder;
}

void PrinterExtruder::cmdM104(GcodeCommand& gcmd)
{
    // Set Extruder Temperature
    const double temp = gcmd.getFloat("S", 0.);
    PrinterExtruder* extruder = selectExtruder(gcmd, temp);
    if (extruder == nullptr)
        return;
    PrinterHeaters* pheaters =
        dynamic_cast<PrinterHeaters*>(
            printer_->lookupObject("heaters").get());
    pheaters->setTemperature(extruder->getHeater(), temp);
}

Task<void> PrinterExtruder::cmdM109(GcodeCommand& gcmd)
{
    // Set Extruder Temperature and Wait
    const double temp = gcmd.getFloat("S", 0.);
    PrinterExtruder* extruder = selectExtruder(gcmd, temp);
    if (extruder == nullptr)
        co_return;
    PrinterHeaters* pheaters =
        dynamic_cast<PrinterHeaters*>(
            printer_->lookupObject("heaters").get());
    co_await pheaters->setTemperatureAndWait(extruder->getHeater(), temp,
                                             gcmd);
}

void PrinterExtruder::cmdActivateExtruder(GcodeCommand& gcmd)
{
    ToolHead* toolhead = lookupToolHead(printer_);
    if (toolhead->getExtruder() == this) {
        gcmd.responder()->respondInfo(
            std::format("Extruder {} already active", name_));
        return;
    }
    gcmd.responder()->respondInfo(
        std::format("Activating extruder {}", name_));
    toolhead->flushStepGeneration();
    toolhead->setExtruder(this, lastPosition_);
    printer_->sendEvent("extruder:activate_extruder");
}

// ---------------------------------------------------------------------------
// add_printer_objects
// ---------------------------------------------------------------------------

void addPrinterObjectsExtruder(ConfigWrapper& config)
{
    Printer* printer = config.getPrinter();
    for (int i = 0; i < 99; ++i) {
        std::string section = "extruder";
        if (i)
            section = std::format("extruder{}", i);
        if (!config.hasSection(section))
            break;
        ConfigWrapper secConfig = config.getSection(section);
        auto pe = std::make_shared<PrinterExtruder>(secConfig, i);
        printer->addObject(section, pe);
    }
}

} // namespace tether::klipper::host
