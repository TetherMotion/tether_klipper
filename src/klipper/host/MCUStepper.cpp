/**
 * @file MCUStepper.cpp
 * @brief KLIPPY-031 — klippy/stepper.py MCU_stepper port.
 */

#include "tether/klipper/host/MCUStepper.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/motion/StepCompress.hpp"

namespace tether::klipper::host {

namespace {

protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

int64_t paramInt(const StatusMap& p, const char* name)
{
    auto it = p.items.find(name);
    if (it == p.items.end())
        return 0;
    if (const auto* i = std::get_if<int64_t>(&it->second.data))
        return *i;
    if (const auto* d = std::get_if<double>(&it->second.data))
        return static_cast<int64_t>(*d);
    return 0;
}

double paramDouble(const StatusMap& p, const char* name)
{
    auto it = p.items.find(name);
    if (it == p.items.end())
        return 0.;
    if (const auto* d = std::get_if<double>(&it->second.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&it->second.data))
        return static_cast<double>(*i);
    return 0.;
}

/// Upstream int(constants.get(name, '0')).
int mcuConstantInt(const Mcu& mcu, const char* name)
{
    const auto& constants = mcu.serial().constants();
    auto it = constants.find(name);
    if (it == constants.end())
        return 0;
    if (const auto* i = std::get_if<int64_t>(&it->second))
        return static_cast<int>(*i);
    if (const auto* s = std::get_if<std::string>(&it->second))
        return std::stoi(*s);
    return 0;
}

/// Resolve a pin's chip to its Mcu (throws before the reference binds).
Mcu& checkedStepMcu(const PinParams& pinParams)
{
    auto* mcu = dynamic_cast<Mcu*>(pinParams.chip);
    if (!mcu)
        throw ConfigError("step_pin is not on an mcu");
    return *mcu;
}

} // namespace

// ---------------------------------------------------------------------------
// MCU_stepper
// ---------------------------------------------------------------------------

MCUStepper::MCUStepper(ConfigWrapper& config,
                       const PinParams& stepPinParams,
                       const PinParams& dirPinParams, double rotationDist,
                       double stepsPerRotation,
                       std::optional<double> stepPulseDuration,
                       bool unitsInRadians)
    : PrinterObject(config.getPrinter())
    , name_(config.getName())
    , rotationDist_(rotationDist)
    , stepsPerRotation_(stepsPerRotation)
    , stepPulseDuration_(stepPulseDuration)
    , unitsInRadians_(unitsInRadians)
    , stepDist_(rotationDist / stepsPerRotation)
    , mcu_(checkedStepMcu(stepPinParams))
    , invertStep_(stepPinParams.invert)
    , invertDir_(dirPinParams.invert)
    , origInvertDir_(dirPinParams.invert)
    , stepPinName_(stepPinParams.pin)
    , dirPinName_(dirPinParams.pin)
{
    if (dirPinParams.chip != stepPinParams.chip)
        throw ConfigError("Stepper dir pin must be on same mcu as step pin");

    oid_ = mcu_.createOid();
    mcu_.registerConfigCallback([this] { buildConfig(); });

    Printer* printer = mcu_.printer();
    auto mq = printer->loadObject(config, "motion_queuing");
    motionQueuing_ =
        dynamic_cast<motion::MotionQueuing*>(mq.get());
    if (!motionQueuing_)
        throw ConfigError("motion_queuing object has unexpected type");
    syncemitter_ =
        motionQueuing_->allocateSyncEmitter(mcu_, name_, true);
    stepqueue_ = syncemitter_->getStepcompress();
    stepqueue_->setInvertSdir(invertDir_ != 0);
    trapq_ = nullptr;

    printer->registerEventHandler(
        "klippy:connect", [this](const EventArgs&) {
            queryMcuPosition();
            return StatusValue{};
        });
}

MCUStepper::~MCUStepper()
{
    if (stepperKinematics_ && stepperKinematicsFree_)
        stepperKinematicsFree_(stepperKinematics_);
}

std::string MCUStepper::getNameShort() const
{
    if (name_.rfind("stepper", 0) == 0)
        return name_.size() > 8 ? name_.substr(8) : "";
    const auto pos = name_.find_last_of(' ');
    return pos == std::string::npos ? name_ : name_.substr(pos + 1);
}

void MCUStepper::setupDefaultPulseDuration(double pulseDuration,
                                           bool stepBothEdge)
{
    if (!stepPulseDuration_)
        stepPulseDuration_ = pulseDuration;
    reqStepBothEdge_ = stepBothEdge;
}

void MCUStepper::buildConfig()
{
    if (!stepPulseDuration_)
        stepPulseDuration_ = 0.000002;
    int invertStep = invertStep_;
    // Check if can enable "step on both edges"
    const int ssbe = mcuConstantInt(mcu_, "STEPPER_STEP_BOTH_EDGE");
    const int sbe = mcuConstantInt(mcu_, "STEPPER_BOTH_EDGE");
    const int sou = mcuConstantInt(mcu_, "STEPPER_OPTIMIZED_UNSTEP");
    bool wantBothEdges = reqStepBothEdge_;
    if (*stepPulseDuration_ > kMinBothEdgeDuration) {
        // Very large step pulse duration — disable step on both edges
        wantBothEdges = false;
    } else if (sbe &&
               *stepPulseDuration_ > kMinOptimizedBothEdgeDuration) {
        wantBothEdges = false;
    } else if (!sbe && !ssbe) {
        wantBothEdges = false;
    } else if (sou) {
        wantBothEdges = false;
    }
    if (!ssbe) {
        // Upstream deprecates the feature on old MCUs.
        if (auto pc = std::dynamic_pointer_cast<PrinterConfig>(
                mcu_.printer()->lookupObject("configfile", nullptr)))
            pc->deprecateMcuCode(mcu_.name(), "STEPPER_STEP_BOTH_EDGE",
                                 mcu_.serial().version());
    }
    if (wantBothEdges) {
        stepBothEdge_ = true;
        invertStep = -1;
        if (sbe) {
            // Older MCU requires step_pulse_ticks=0 to enable
            stepPulseDuration_ = 0.;
        }
    }
    const int64_t stepPulseTicks =
        mcu_.secondsToClock(*stepPulseDuration_);
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "config_stepper oid=%d step_pin=%s dir_pin=%s"
                  " invert_step=%d step_pulse_ticks=%u",
                  oid_, stepPinName_.c_str(), dirPinName_.c_str(),
                  invertStep, static_cast<unsigned>(stepPulseTicks));
    mcu_.addConfigCmd(buf);
    std::snprintf(buf, sizeof(buf), "reset_step_clock oid=%d clock=0",
                  oid_);
    mcu_.addConfigCmd(buf, false, true);
    stepCmdTag_ =
        mcu_.lookupCommand("queue_step oid=%c interval=%u count=%hu"
                           " add=%hi")
            .commandTag();
    dirCmdTag_ =
        mcu_.lookupCommand("set_next_step_dir oid=%c dir=%c")
            .commandTag();
    resetCmdTag_ =
        mcu_.lookupCommand("reset_step_clock oid=%c clock=%u")
            .commandTag();
    getPositionCmd_ = mcu_.lookupQueryCommand(
        "stepper_get_position oid=%c", "stepper_position oid=%c pos=%i",
        std::optional<uint8_t>(static_cast<uint8_t>(oid_)));
    const int64_t maxErrorTicks =
        mcu_.secondsToClock(kMaxStepcompressError);
    stepqueue_->fill(oid_, maxErrorTicks, stepCmdTag_, dirCmdTag_);
}

void MCUStepper::setupItersolveCartesian(char axis)
{
    setStepperKinematics(motion::cartesianStepperAlloc(axis),
                         motion::cartesianStepperFree);
}

MCUStepper::SkHandle MCUStepper::setStepperKinematics(
    motion::StepperKinematics* sk, SkFreeFn freeFn)
{
    SkHandle old{stepperKinematics_, stepperKinematicsFree_};
    int64_t mcuPos = 0;
    if (old.sk)
        mcuPos = getMcuPosition();
    stepperKinematics_ = sk;
    stepperKinematicsFree_ = freeFn;
    syncemitter_->setStepperKinematics(stepperKinematics_);
    setTrapq(trapq_);
    setMcuPosition(mcuPos);
    return old;
}

void MCUStepper::setRotationDistance(double rotationDist)
{
    const int64_t mcuPos = getMcuPosition();
    rotationDist_ = rotationDist;
    stepDist_ = rotationDist / stepsPerRotation_;
    setTrapq(trapq_);
    setMcuPosition(mcuPos);
}

void MCUStepper::setDirInverted(bool invertDir)
{
    const bool inv = invertDir != 0;
    if (inv == (invertDir_ != 0))
        return;
    invertDir_ = inv ? 1 : 0;
    stepqueue_->setInvertSdir(inv);
    EventArgs args;
    args.push_back(statusString(name_));
    mcu_.printer()->sendEvent("stepper:set_dir_inverted", args);
}

double MCUStepper::calcPositionFromCoord(double x, double y, double z) const
{
    return motion::itersolveCalcPositionFromCoord(
        *stepperKinematics_, x, y, z);
}

void MCUStepper::setPosition(double x, double y, double z)
{
    const int64_t mcuPos = getMcuPosition();
    motion::itersolveSetPosition(*stepperKinematics_, x, y, z);
    setMcuPosition(mcuPos);
}

double MCUStepper::getCommandedPosition() const
{
    return motion::itersolveGetCommandedPos(*stepperKinematics_);
}

int64_t MCUStepper::getMcuPosition(std::optional<double> cmdPos) const
{
    // Upstream: cmd_pos if cmd_pos is not None else get_commanded_position()
    // (lazy — kinematics may be unbound).
    const double pos =
        (cmdPos ? *cmdPos : getCommandedPosition()) + mcuPositionOffsetDist_;
    const double mcuPos = pos / stepDist_;
    if (mcuPos >= 0.)
        return static_cast<int64_t>(mcuPos + 0.5);
    return static_cast<int64_t>(mcuPos - 0.5);
}

void MCUStepper::setMcuPosition(int64_t mcuPos)
{
    const double mcuPosDist = mcuPos * stepDist_;
    mcuPositionOffsetDist_ =
        mcuPosDist - getCommandedPosition();
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[stepper] %s setMcuPos=%lld cmd=%.4f off=%.4f\n",
                     name_.c_str(), (long long)mcuPos,
                     getCommandedPosition(), mcuPositionOffsetDist_);
}

int64_t MCUStepper::getPastMcuPosition(double printTime) const
{
    const int64_t clock = mcu_.printTimeToClock(printTime);
    const int64_t pos = stepqueue_->findPastPosition(clock);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[stepper] %s pastPos pt=%.6f clk=%lld -> %lld\n",
                     name_.c_str(), printTime, (long long)clock,
                     (long long)pos);
    return pos;
}

double MCUStepper::mcuToCommandedPosition(int64_t mcuPos) const
{
    return mcuPos * stepDist_ - mcuPositionOffsetDist_;
}

std::vector<motion::PullHistorySteps> MCUStepper::dumpSteps(
    int max, uint64_t startClock, uint64_t endClock) const
{
    std::vector<motion::PullHistorySteps> buf(max);
    const int count =
        stepqueue_->extractOld(buf.data(), max, startClock, endClock);
    buf.resize(count);
    return buf;
}

motion::TrapQ* MCUStepper::setTrapq(motion::TrapQ* tq)
{
    motion::itersolveSetTrapq(*stepperKinematics_, tq, stepDist_);
    motion::TrapQ* old = trapq_;
    trapq_ = tq;
    return old;
}

void MCUStepper::addActiveCallback(std::function<void(double)> cb)
{
    activeCallbacks_.push_back(std::move(cb));
    if (activeCallbacks_.size() == 1) {
        flushCallbackId_ = motionQueuing_->registerFlushCallback(
            [this](double mustFlushTime, double maxStepGenTime) {
                checkActive(mustFlushTime, maxStepGenTime);
            });
    }
}

void MCUStepper::checkActive(double mustFlushTime, double maxStepGenTime)
{
    // TetherKernel backend: the step source knows upcoming plan
    // windows; otherwise consult the trapq as upstream.
    const double ret =
        (syncemitter_ && syncemitter_->stepSource())
            ? syncemitter_->stepSource()->checkActive(
                  *stepperKinematics_, maxStepGenTime)
            : motion::itersolveCheckActive(*stepperKinematics_,
                                           maxStepGenTime);
    if (ret == 0.)
        return; // stepper still not active
    motionQueuing_->unregisterFlushCallback(*flushCallbackId_);
    flushCallbackId_.reset();
    auto cbs = std::move(activeCallbacks_);
    activeCallbacks_.clear();
    for (auto& cb : cbs)
        cb(ret);
}

bool MCUStepper::isActiveAxis(char axis) const
{
    return motion::itersolveIsActiveAxis(*stepperKinematics_, axis) != 0;
}

void MCUStepper::noteHomingEnd()
{
    if (stepqueue_->reset(0) != 0)
        throw McuError("Internal error in stepcompress");
    syncemitter_->queueMsg(0, resetCmdTag_,
                           {static_cast<int32_t>(oid_), 0});
    queryMcuPosition();
}

void MCUStepper::queryMcuPosition()
{
    mcuPositionQueries_.push_back(queryMcuPositionTask());
}

host::Task<void> MCUStepper::queryMcuPositionTask()
{
    if (mcu_.isFileoutput() || !getPositionCmd_)
        co_return;
    try {
        // GCC 11 ICEs when an initializer_list of class-type elements is
        // materialized inside a co_await expression — hoist it out.
        const std::vector<protocol::ParamValue> sendArgs{pi(oid_)};
        ResponseParams params = co_await getPositionCmd_->send(sendArgs);
        int64_t lastPos = paramInt(params, "pos");
        if (invertDir_)
            lastPos = -lastPos;
        const double receiveTime =
            paramDouble(params, "#receive_time");
        const double printTime = mcu_.estimatedPrintTime(receiveTime);
        const int64_t clock = mcu_.printTimeToClock(printTime);
        if (stepqueue_->setLastPosition(clock, lastPos) != 0)
            throw McuError("Internal error in stepcompress");
        setMcuPosition(lastPos);
        // Upstream send_event("stepper:sync_mcu_position", self); StatusValue
        // cannot carry object pointers, so the stepper name is sent instead.
        EventArgs args;
        args.push_back(statusString(name_));
        mcu_.printer()->sendEvent("stepper:sync_mcu_position", args);
    } catch (const std::exception& e) {
        // Upstream raises through the klippy:connect dispatch; a stored
        // Task exception would be silently dropped, so shut down here.
        mcu_.printer()->invokeShutdown(e.what());
    }
    co_return;
}

} // namespace tether::klipper::host
