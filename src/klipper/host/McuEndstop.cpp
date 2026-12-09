/**
 * @file McuEndstop.cpp
 * @brief KLIPPY-024 — MCU_trsync / TriggerDispatch / MCU_endstop and the
 * trdispatch.c cross-MCU state machine, ported from klippy/mcu.py and
 * klippy/chelper/trdispatch.c.
 */

#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Printer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace tether::klipper::host {

namespace {

/// Extract an integer field from response params (0 when absent).
int64_t paramInt(const ResponseParams& p, const char* name)
{
    auto it = p.items.find(name);
    if (it == p.items.end())
        return 0;
    if (auto i = std::get_if<int64_t>(&it->second.data))
        return *i;
    if (auto d = std::get_if<double>(&it->second.data))
        return static_cast<int64_t>(*d);
    if (auto b = std::get_if<bool>(&it->second.data))
        return *b ? 1 : 0;
    return 0;
}

/// Integer ParamValue for wire commands.
protocol::ParamValue pi(int64_t v)
{
    protocol::ParamValue pv;
    pv.integer = static_cast<int32_t>(v);
    pv.isInteger = true;
    return pv;
}

/// msgblock.c PR_NEVER equivalent for host-time comparisons.
constexpr double kNever = 9999999999999999.;

} // namespace

// ---------------------------------------------------------------------------
// TrDispatch / TrDispatchMcu (trdispatch.c port)
// ---------------------------------------------------------------------------

TrDispatchMcu& TrDispatch::addMcu(McuSerial& serial, uint32_t cmdQueue,
                                  int oid)
{
    mcus_.push_back(
        std::make_unique<TrDispatchMcu>(*this, serial, cmdQueue, oid));
    return *mcus_.back();
}

void TrDispatch::start(uint8_t reason)
{
    // Upstream trdispatch_start: single-threaded here, no lock needed.
    if (isActive_ || mcus_.empty())
        return;
    dispatchReason_ = reason;
    isActive_ = canTrigger_ = true;
}

void TrDispatch::stop()
{
    isActive_ = false;
}

void TrDispatchMcu::setup(int64_t lastStatusClock, int64_t expireClock,
                          int64_t expireTicks, int64_t minExtendTicks)
{
    lastStatusClock_ = lastStatusClock;
    expireClock_ = expireClock;
    expireTicks_ = expireTicks;
    minExtendTicks_ = minExtendTicks;
    // serialqueue_get_clock_est snapshot (upstream stores ce at setup).
    ce_ = serial_->clockEstimate();
}

void TrDispatchMcu::sendTrigger()
{
    // trsync_trigger oid=%c reason=%c  (reason = td->dispatch_reason)
    serial_->send("trsync_trigger oid=%c reason=%c",
                  {pi(oid_),
                   pi(td_->dispatchReason())},
                  0, 0, cq_);
}

void TrDispatchMcu::sendSetTimeout()
{
    // trsync_set_timeout oid=%c clock=%u  with req_clock = expire_clock.
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[trdispatch] sendSetTimeout oid=%u expire=%lld\n",
                     oid_, (long long)expireClock_);
    serial_->send("trsync_set_timeout oid=%c clock=%u",
                  {pi(oid_),
                   pi(
                       static_cast<uint32_t>(expireClock_))},
                  0, expireClock_, cq_);
}

void TrDispatch::handleState(TrDispatchMcu& tdm,
                             const ResponseParams& params, double eventtime)
{
    if (!canTrigger_)
        return;
    const int64_t canTrigger = paramInt(params, "can_trigger");
    const uint32_t clock32 =
        static_cast<uint32_t>(paramInt(params, "clock") & 0xffffffff);

    if (!canTrigger) {
        // An MCU reports trigger or timeout - propagate to all MCUs.
        canTrigger_ = false;
        for (auto& m : mcus_)
            m->sendTrigger();
        return;
    }

    // MCU still working - update last_status_clock.
    // Upstream refreshes the clock estimate on every state message
    // (serialqueue_get_clock_est inside handle_trsync_state).
    tdm.ce_ = tdm.serial_->clockEstimate();
    const int64_t estMsgClock =
        clockFromTime(tdm.ce_, eventtime);
    tdm.lastStatusClock_ = clockFromClock32(estMsgClock, clock32);

    // Determine minimum acknowledged time among all MCUs (upstream finds
    // the smallest status_time and the second-smallest).
    double minTime = kNever, nextMinTime = kNever;
    TrDispatchMcu* minTdm = nullptr;
    for (auto& m : mcus_) {
        const double statusTime =
            clockToTime(m->ce_, m->lastStatusClock_);
        if (statusTime < nextMinTime) {
            nextMinTime = statusTime;
            if (statusTime < minTime) {
                nextMinTime = minTime;
                minTime = statusTime;
                minTdm = m.get();
            }
        }
    }
    if (nextMinTime == kNever)
        nextMinTime = minTime;

    // Send trsync_set_timeout to MCUs whose expire time can be extended.
    for (auto& m : mcus_) {
        const double statusTime =
            (m.get() == minTdm) ? nextMinTime : minTime;
        const int64_t expire =
            clockFromTime(m->ce_, statusTime) + m->expireTicks_;
        if (expire - m->expireClock_ >= m->minExtendTicks_) {
            m->expireClock_ = expire;
            m->sendSetTimeout();
        }
    }
}

// ---------------------------------------------------------------------------
// McuTrsync (mcu.py MCU_trsync port)
// ---------------------------------------------------------------------------

McuTrsync::McuTrsync(Mcu& mcu, TrDispatch& trdispatch)
    : mcu_(mcu)
    , trdispatch_(trdispatch)
    , reactor_(mcu.printer()->reactor())
    , oid_(mcu.createOid())
    , cmdQueue_(static_cast<uint32_t>(mcu.allocCommandQueue()))
{
    trdispatchMcu_ = &trdispatch_.addMcu(mcu_.serial(), cmdQueue_, oid_);
    mcu_.registerConfigCallback([this]() { buildConfig(); });
    mcu_.printer()->registerEventHandler(
        "klippy:shutdown", [this](const EventArgs&) {
            shutdown();
            return StatusValue{};
        });
}

void McuTrsync::addStepper(TriggerStepper* stepper)
{
    if (std::find(steppers_.begin(), steppers_.end(), stepper) !=
        steppers_.end())
        return;
    steppers_.push_back(stepper);
}

void McuTrsync::buildConfig()
{
    // Setup config (upstream _build_config).
    mcu_.addConfigCmd("config_trsync oid=" + std::to_string(oid_));
    mcu_.addConfigCmd(
        "trsync_start oid=" + std::to_string(oid_) +
            " report_clock=0 report_ticks=0 expire_reason=0",
        false, true);

    // Lookup commands.
    trsyncStartCmd_ = mcu_.lookupCommand(
        "trsync_start oid=%c report_clock=%u report_ticks=%u"
        " expire_reason=%c",
        cmdQueue_);
    trsyncSetTimeoutCmd_ = mcu_.lookupCommand(
        "trsync_set_timeout oid=%c clock=%u", cmdQueue_);
    trsyncTriggerCmd_ = mcu_.lookupCommand(
        "trsync_trigger oid=%c reason=%c", cmdQueue_);
    trsyncQueryCmd_ = mcu_.lookupQueryCommand(
        "trsync_trigger oid=%c reason=%c",
        "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u",
        oid_, cmdQueue_);
    stepperStopCmd_ = mcu_.lookupCommand(
        "stepper_stop_on_trigger oid=%c trsync_oid=%c", cmdQueue_);
}

void McuTrsync::shutdown()
{
    if (triggerCompletion_)
        triggerCompletion_->complete(false);
}

void McuTrsync::handleTrsyncState(const ResponseParams& params)
{
    // Upstream the trdispatch fastreader processes every trsync_state
    // while a dispatch is active (expire extension + trigger fan-out);
    // it is only registered between trdispatch_start/stop.
    if (trdispatch_.isActive()) {
        double eventtime = 0.;
        if (auto it = params.items.find("#receive_time");
            it != params.items.end()) {
            if (auto d = std::get_if<double>(&it->second.data))
                eventtime = *d;
        }
        trdispatch_.handleState(*trdispatchMcu_, params, eventtime);
    }
    if (paramInt(params, "can_trigger") == 0) {
        if (triggerCompletion_) {
            const int64_t reason = paramInt(params, "trigger_reason");
            const bool isFailure = reason >= kTrsyncCommsTimeout;
            triggerCompletion_->complete(isFailure);
            triggerCompletion_.reset();
        }
    } else if (homeEndClock_) {
        const uint32_t clock32 =
            static_cast<uint32_t>(paramInt(params, "clock") & 0xffffffff);
        const int64_t clock =
            mcu_.clock32ToClock64(clock32);
        if (clock >= *homeEndClock_) {
            homeEndClock_.reset();
            trsyncTriggerCmd_->send(
                {pi(oid_),
                 pi(kTrsyncPastEndTime)});
        }
    }
}

void McuTrsync::start(double printTime, double reportOffset,
                      const Completion<bool>& triggerCompletion,
                      double expireTimeout)
{
    triggerCompletion_ = triggerCompletion;
    homeEndClock_.reset();

    // Upstream passes the toolhead's last_move_time, which can lag real
    // time while serial round-trips run between queued moves.  The expire
    // chain needs ~MIN_REQTIME_DELTA of runway to stay ahead of the
    // device, so never arm earlier than the current estimated print time.
    double nowPrintTime =
        mcu_.estimatedPrintTime(reactor_.monotonic());
    // The serial queue's clock estimate is the same estimate that
    // schedules req_clock releases; prefer it when sane so the expire
    // anchor cannot diverge from the delivery clock.
    const auto& ce = mcu_.serial().clockEstimate();
    if (ce.estFreq > 0. && ce.estFreq < 1e11)
        nowPrintTime = std::max(
            nowPrintTime,
            mcu_.clockToPrintTime(mcu_.serial().currentClock()));
    const int64_t clock =
        mcu_.printTimeToClock(std::max(printTime, nowPrintTime));
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[trsync %d] start ptClk=%lld nowClk=%lld"
                     " clock=%lld\n",
                     (int)oid_,
                     (long long)mcu_.printTimeToClock(printTime),
                     (long long)mcu_.printTimeToClock(nowPrintTime),
                     (long long)clock);
    const int64_t expireTicks = mcu_.secondsToClock(expireTimeout);
    const int64_t expireClock = clock + expireTicks;
    const int64_t reportTicks =
        mcu_.secondsToClock(expireTimeout * 0.3);
    const int64_t reportClock =
        clock + static_cast<int64_t>(reportTicks * reportOffset + 0.5);
    const int64_t minExtendTicks =
        static_cast<int64_t>(reportTicks * 0.8 + 0.5);

    trdispatchMcu_->setup(clock, expireClock, expireTicks, minExtendTicks);

    responseTrsync_ = mcu_.registerSerialResponse(
        [this](const ResponseParams& p) { handleTrsyncState(p); },
        "trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u",
        oid_);

    trsyncStartCmd_->send(
        {pi(oid_),
         pi(
             static_cast<uint32_t>(reportClock)),
         pi(
             static_cast<uint32_t>(reportTicks)),
         pi(kTrsyncCommsTimeout)},
        0, clock);

    for (auto* s : steppers_) {
        stepperStopCmd_->send(
            {pi(s->getOid()),
             pi(oid_)});
    }

    trsyncSetTimeoutCmd_->send(
        {pi(oid_),
         pi(
             static_cast<uint32_t>(expireClock))},
        0, clock);
}

void McuTrsync::setHomeEndTime(double homeEndTime)
{
    homeEndClock_ = mcu_.printTimeToClock(homeEndTime);
}

Task<int> McuTrsync::stop()
{
    if (responseTrsync_) {
        responseTrsync_->unregister();
        responseTrsync_.reset();
    }
    triggerCompletion_.reset();
    if (mcu_.isFileoutput())
        co_return kTrsyncEndstopHit;
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{
        pi(oid_), pi(kTrsyncHostRequest)};
    auto params = co_await trsyncQueryCmd_->send(args);
    for (auto* s : steppers_)
        s->noteHomingEnd();
    co_return static_cast<int>(paramInt(params, "trigger_reason"));
}

// ---------------------------------------------------------------------------
// TriggerDispatch
// ---------------------------------------------------------------------------

TriggerDispatch::TriggerDispatch(Mcu& mcu) : mcu_(mcu)
{
    trsyncs_.push_back(std::make_unique<McuTrsync>(mcu, trdispatch_));
}

void TriggerDispatch::addStepper(TriggerStepper* stepper)
{
    // Upstream: find-or-create the McuTrsync for the stepper's MCU.
    McuTrsync* trsync = nullptr;
    for (auto& t : trsyncs_) {
        if (t->getMcu() == stepper->getMcu()) {
            trsync = t.get();
            break;
        }
    }
    if (!trsync) {
        trsyncs_.push_back(
            std::make_unique<McuTrsync>(*stepper->getMcu(), trdispatch_));
        trsync = trsyncs_.back().get();
    }
    trsync->addStepper(stepper);

    // Check for unsupported multi-mcu shared stepper rails.
    const std::string& sname = stepper->getName();
    if (sname.rfind("stepper_", 0) == 0) {
        for (auto& ot : trsyncs_) {
            if (ot.get() == trsync)
                continue;
            for (auto* s : ot->getSteppers()) {
                if (s->getName().rfind(sname.substr(0, 9), 0) == 0) {
                    throw ConfigError(
                        "Multi-mcu homing not supported on multi-mcu "
                        "shared axis");
                }
            }
        }
    }
}

std::vector<TriggerStepper*> TriggerDispatch::getSteppers() const
{
    std::vector<TriggerStepper*> out;
    for (auto& t : trsyncs_)
        for (auto* s : t->getSteppers())
            out.push_back(s);
    return out;
}

Completion<bool> TriggerDispatch::start(double printTime)
{
    auto& reactor = mcu_.printer()->reactor();
    triggerCompletion_ = Completion<bool>(reactor);
    const double expireTimeout = trsyncs_.size() == 1
                                     ? kTrsyncSingleMcuTimeout
                                     : kTrsyncTimeout;
    const size_t n = trsyncs_.size();
    for (size_t i = 0; i < n; ++i) {
        const double reportOffset = static_cast<double>(i) /
                                    static_cast<double>(n);
        trsyncs_[i]->start(printTime, reportOffset,
                           *triggerCompletion_, expireTimeout);
    }
    trdispatch_.start(kTrsyncHostRequest);
    return *triggerCompletion_;
}

Task<void> TriggerDispatch::waitEnd(double endTime)
{
    trsyncs_.front()->setHomeEndTime(endTime);
    if (mcu_.isFileoutput())
        triggerCompletion_->complete(true);
    // Await a frame-local copy: the waiter slot must die with this
    // coroutine's frame, not with the shared TriggerDispatch member.
    co_await Completion<bool>(*triggerCompletion_);
}

Task<int> TriggerDispatch::stop()
{
    trdispatch_.stop();
    int firstErr = -1;
    int firstRes = -1;
    for (auto& t : trsyncs_) {
        const int res = co_await t->stop();
        if (firstRes < 0)
            firstRes = res;
        if (res >= kTrsyncCommsTimeout && firstErr < 0)
            firstErr = res;
    }
    co_return firstErr >= 0 ? firstErr : firstRes;
}

// ---------------------------------------------------------------------------
// McuEndstop
// ---------------------------------------------------------------------------

McuEndstop::McuEndstop(Mcu& mcu, const PinParams& pinParams)
    : PrinterObject(mcu.printer())
    , mcu_(mcu)
    , pinName_(pinParams.pin)
    , pullup_(pinParams.pullup)
    , invert_(pinParams.invert)
    , oid_(mcu.createOid())
    , dispatch_(mcu)
{
    mcu_.registerConfigCallback([this]() { buildConfig(); });
}

void McuEndstop::buildConfig()
{
    // Setup config (upstream _build_config).
    mcu_.addConfigCmd("config_endstop oid=" + std::to_string(oid_) +
                      " pin=" + pinName_ +
                      " pull_up=" + std::to_string(pullup_));
    mcu_.addConfigCmd(
        "endstop_home oid=" + std::to_string(oid_) +
            " clock=0 sample_ticks=0 sample_count=0 rest_ticks=0"
            " pin_value=0 trsync_oid=0 trigger_reason=0",
        false, true);

    // Lookup commands on the dispatch command queue.
    const uint32_t cq = dispatch_.getCommandQueue();
    homeCmd_ = mcu_.lookupCommand(
        "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c"
        " rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c",
        cq);
    queryCmd_ = mcu_.lookupQueryCommand(
        "endstop_query_state oid=%c",
        "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c",
        oid_, cq);
}

Completion<bool> McuEndstop::homeStart(double printTime, double sampleTime,
                                       int sampleCount, double restTime,
                                       bool triggered)
{
    const int64_t clock = mcu_.printTimeToClock(printTime);
    restTicks_ = mcu_.printTimeToClock(printTime + restTime) - clock;
    auto completion = dispatch_.start(printTime);
    homeCmd_->send(
        {pi(oid_),
         pi(
             static_cast<uint32_t>(clock)),
         pi(
             static_cast<uint32_t>(mcu_.secondsToClock(sampleTime))),
         pi(sampleCount),
         pi(
             static_cast<uint32_t>(restTicks_)),
         pi(
             static_cast<uint32_t>((triggered ? 1 : 0) ^ (invert_ != 0))),
         pi(dispatch_.getOid()),
         pi(kTrsyncEndstopHit)},
        0, clock);
    return completion;
}

Task<double> McuEndstop::homeWait(double homeEndTime)
{
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[endstop %d] homeWait: waitEnd\n",
                     (int)oid_);
    co_await dispatch_.waitEnd(homeEndTime);
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[endstop %d] homeWait: disarm\n",
                     (int)oid_);
    homeCmd_->send({pi(oid_),
                    pi(0),
                    pi(0),
                    pi(0),
                    pi(0),
                    pi(0),
                    pi(0),
                    pi(0)});
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[endstop %d] homeWait: dispatch stop\n",
                     (int)oid_);
    const int res = co_await dispatch_.stop();
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[endstop %d] homeWait: stop res=%d\n",
                     (int)oid_, res);
    if (res >= kTrsyncCommsTimeout)
        throw CommandError("Communication timeout during homing");
    if (res != kTrsyncEndstopHit)
        co_return 0.;
    if (mcu_.isFileoutput())
        co_return homeEndTime;
    if (getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[endstop %d] homeWait: query state\n",
                     (int)oid_);
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{pi(oid_)};
    auto params = co_await queryCmd_->send(args);
    const int64_t nextClock =
        mcu_.clock32ToClock64(
            static_cast<uint32_t>(paramInt(params, "next_clock") &
                                  0xffffffff));
    co_return mcu_.clockToPrintTime(nextClock - restTicks_);
}

Task<int> McuEndstop::queryEndstop(double printTime)
{
    const int64_t clock = mcu_.printTimeToClock(printTime);
    if (mcu_.isFileoutput())
        co_return 0;
    // GCC 11 ICEs when an initializer_list of class-type elements is
    // materialized inside a co_await expression — hoist it out.
    const std::vector<protocol::ParamValue> args{pi(oid_)};
    auto params = co_await queryCmd_->send(args, clock, 0, true);
    co_return static_cast<int>(paramInt(params, "pin_value")) ^
           (invert_ != 0 ? 1 : 0);
}

} // namespace tether::klipper::host
