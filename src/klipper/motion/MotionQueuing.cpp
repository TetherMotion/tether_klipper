#include "tether/klipper/motion/MotionQueuing.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

namespace tether::klipper::motion {

namespace {

/// Coroutine sleep until an absolute reactor monotonic time.
host::Task<void> sleepUntil(host::Reactor& reactor, double wakeTime)
{
    host::Completion<void> done(reactor);
    const bool dbg = std::getenv("HOMING_DEBUG") != nullptr;
    if (dbg)
        std::fprintf(stderr, "[sleep] register wake=%.4f\n", wakeTime);
    // Capture done by value: the timer may fire after this coroutine's
    // frame (and its `done` local) is gone.
    reactor.registerTimer(
        [done, dbg, wakeTime](double) -> double {
            if (dbg)
                std::fprintf(stderr, "[sleep] timer fired wake=%.4f\n",
                             wakeTime);
            done.complete();
            return host::Reactor::NEVER;
        },
        wakeTime);
    co_await done;
    if (dbg)
        std::fprintf(stderr, "[sleep] resumed wake=%.4f\n", wakeTime);
}

/// Last whitespace-separated token of @p name, truncated to 15 bytes
/// (upstream `name.split()[-1]` / `[:15]`).
std::string emitterThreadName(const std::string& name)
{
    const auto pos = name.find_last_of(" \t");
    std::string s =
        pos == std::string::npos ? name : name.substr(pos + 1);
    if (s.size() > 15)
        s.resize(15);
    return s;
}

} // namespace

// ---------------------------------------------------------------------------
// DripCompletion
// ---------------------------------------------------------------------------

void DripCompletion::complete()
{
    flag_.store(true);
    std::shared_ptr<host::Completion<bool>> w;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        w = currentWaiter_;
    }
    if (w)
        w->complete(true);
}

host::Task<bool> DripCompletion::wait(double wakeTime)
{
    if (test())
        co_return true;
    auto wake = std::make_shared<host::Completion<bool>>(reactor_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        currentWaiter_ = wake;
    }
    // Re-check under no lock: if complete() ran before the waiter was
    // installed it saw no waiter — complete the wake ourselves.
    if (test())
        wake->complete(true);
    const auto timer = reactor_.registerTimer(
        [wake](double) -> double {
            wake->complete(false);
            return host::Reactor::NEVER;
        },
        wakeTime);
    // Await a frame-local copy: the waiter slot must die with this
    // coroutine's frame, not with the shared DripCompletion waiter.
    const bool result =
        co_await host::Completion<bool>(*wake);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (currentWaiter_ == wake)
            currentWaiter_.reset();
    }
    reactor_.unregisterTimer(timer);
    co_return result;
}

// ---------------------------------------------------------------------------
// MotionQueuing
// ---------------------------------------------------------------------------

MotionQueuing::MotionQueuing(host::Printer& printer)
    : host::PrinterObject(&printer)
    , reactor_(printer.reactor())
    , printer_(printer)
{
    // self.mcu = self.all_mcus[0]; can_pause = not mcu.is_fileoutput()
    for (auto& [name, obj] : printer_.lookupObjects("mcu")) {
        if (auto* mcu = dynamic_cast<host::Mcu*>(obj.get())) {
            primaryMcu_ = mcu;
            break;
        }
    }
    if (!primaryMcu_)
        throw host::ConfigError(
            "motion_queuing requires at least one mcu");
    canPause_ = !primaryMcu_->isFileoutput();

    printer_.registerEventHandler(
        "klippy:shutdown",
        [this](const host::EventArgs&) -> host::StatusValue {
            canPause_ = false;
            return host::statusNull();
        });

    flushTimer_ = reactor_.registerTimer(
        [this](double eventtime) -> double {
            return canPause_ ? flushHandler(eventtime)
                             : flushHandlerDebug(eventtime);
        });
}

MotionQueuing::~MotionQueuing()
{
    if (flushTimer_)
        reactor_.unregisterTimer(flushTimer_);
}

// -- C trapq tracking --------------------------------------------------------

TrapQ* MotionQueuing::allocateTrapq()
{
    auto tq = std::make_unique<TrapQ>();
    TrapQ* raw = tq.get();
    trapqs_.push_back(raw);
    ownedTrapqs_.push_back(std::move(tq));
    return raw;
}

void MotionQueuing::wipeTrapq(TrapQ* trapq)
{
    // Expire any remaining movement in the trapq (force to history list)
    trapq->finalizeMoves(host::Reactor::NEVER, 0.);
}

// -- C steppersync tracking --------------------------------------------------

SyncEmitter* MotionQueuing::allocateSyncEmitter(host::Mcu& mcu,
                                                const std::string& name,
                                                bool allocStepcompress)
{
    StepperSync* ss = nullptr;
    for (auto& [ssMcu, ssPtr] : steppersyncs_) {
        if (ssMcu == &mcu) {
            ss = ssPtr;
            break;
        }
    }
    if (!ss) {
        ss = mgr_.allocStepperSync();
        steppersyncs_.emplace_back(&mcu, ss);
    }
    SyncEmitter* se = ss->allocSyncEmitter(
        emitterThreadName(name), allocStepcompress);
    syncemitters_.push_back(se);
    syncemitterToName_[se] = name;
    return se;
}

void MotionQueuing::setupMcuMovequeue(host::Mcu& mcu,
                                      host::McuSerial* serial,
                                      int moveCount)
{
    StepperSync* ss = nullptr;
    for (auto& [ssMcu, ssPtr] : steppersyncs_) {
        if (ssMcu == &mcu) {
            ss = ssPtr;
            break;
        }
    }
    if (!ss) {
        ss = mgr_.allocStepperSync();
        steppersyncs_.emplace_back(&mcu, ss);
    }
    // Upstream steppersync_setup_movequeue allocates a dedicated command
    // queue; Tether orders outbound traffic globally so the id is only
    // used for stats, but keep a real one for fidelity.
    uint32_t cqId = 0;
    void* cq = nullptr;
    if (serial) {
        cqId = serial->allocCommandQueue();
        cq = reinterpret_cast<void*>(static_cast<uintptr_t>(cqId));
    }
    ss->setupMoveQueue(nullptr, cq, moveCount);
    if (!serial) {
        const double mcuFreq =
            static_cast<double>(mcu.secondsToClock(1.));
        ss->setTime(0., mcuFreq);
        return;
    }
    host::McuSerial& ser = *serial;
    // Upstream serialqueue_send_batch: encode each queued message and
    // hand it to the serial queue paced by min_clock/req_clock.
    ss->setBatchSink([&ser, cqId](std::deque<QueuedStepMessage>&& msgs) {
        for (auto& m : msgs) {
            std::vector<protocol::ParamValue> params;
            params.reserve(m.params.size());
            for (const int32_t v : m.params) {
                protocol::ParamValue pv;
                pv.integer = v;
                pv.isInteger = true;
                params.push_back(pv);
            }
            std::vector<uint8_t> content;
            if (!protocol::encodeMessage(ser.dict(),
                                         static_cast<uint16_t>(m.msgid),
                                         params, content))
                continue;
            ser.rawSend({std::move(content),
                         static_cast<int64_t>(m.minClock),
                         static_cast<int64_t>(m.reqClock), cqId});
        }
    });
    const double mcuFreq =
        static_cast<double>(mcu.secondsToClock(1.));
    ss->setTime(0., mcuFreq);
}

// -- MCU clock calibration ----------------------------------------------------

std::pair<bool, std::string> MotionQueuing::stats(double eventtime)
{
    // Globally calibrate mcu clocks (and step generation clocks)
    const double syncTime = lastStepGenTime_;
    for (auto& [mcu, ss] : steppersyncs_) {
        auto [offset, freq] = mcu->calibrateClock(syncTime, eventtime);
        ss->setTime(offset, freq);
    }
    // Calculate history expiration
    const double estPrintTime = primaryMcu_->estimatedPrintTime(eventtime);
    clearHistoryTime_ = std::max(0., estPrintTime - kMoveHistoryExpire);
    return {false, ""};
}

// -- Flush notification callbacks ---------------------------------------------

size_t MotionQueuing::registerFlushCallback(FlushCallback cb,
                                            bool canAddTrapq)
{
    const size_t id = nextFlushCallbackId_++;
    if (canAddTrapq)
        flushCallbacks_.insert(flushCallbacks_.begin(),
                               {id, std::move(cb)});
    else
        flushCallbacks_.emplace_back(id, std::move(cb));
    return id;
}

void MotionQueuing::unregisterFlushCallback(size_t id)
{
    auto it = std::find_if(flushCallbacks_.begin(), flushCallbacks_.end(),
                           [id](const auto& p) { return p.first == id; });
    if (it != flushCallbacks_.end())
        flushCallbacks_.erase(it);
}

// -- Kinematic step generation scan window -------------------------------------

void MotionQueuing::checkStepGenerationScanWindows()
{
    double kinFlushDelay = kSdsCheckTime;
    for (auto* se : syncemitters_) {
        auto* sk = se->getStepperKinematics();
        if (!sk)
            continue;
        TrapQ* tq = itersolveGetTrapq(*sk);
        if (!tq && !se->stepSource())
            continue;
        kinFlushDelay = std::max(
            kinFlushDelay,
            std::max(itersolveGetGenStepsPreActive(*sk),
                     itersolveGetGenStepsPostActive(*sk)));
    }
    kinFlushDelay_ = kinFlushDelay;
}

// -- Flush tracking ------------------------------------------------------------

void MotionQueuing::advanceFlushTime(double wantFlushTime,
                                     double wantStepGenTime)
{
    const double flushTime =
        std::max({wantFlushTime, lastFlushTime_,
                  wantStepGenTime - kStepcompressFlushTime});
    const double stepGenTime =
        std::max({wantStepGenTime, lastStepGenTime_, flushTime});
    // Invoke flush callbacks (if any).  Upstream unregister_flush_callback
    // replaces the list object, so callbacks that unregister themselves
    // (e.g. MCUStepper::check_active) do not disturb the current
    // iteration — snapshot the callbacks to match that semantics.
    {
        auto guard = reactor_.assertNoPause();
        const auto callbacks = flushCallbacks_;
        for (auto& [id, cb] : callbacks)
            cb(flushTime, stepGenTime);
    }
    // Determine maximum history to keep
    const double trapqFreeTime = stepGenTime - kinFlushDelay_;
    double clearHistoryTime = clearHistoryTime_;
    if (!canPause_)
        clearHistoryTime =
            std::max(0., trapqFreeTime - kMoveHistoryExpire);
    // Generate stepper movement and transmit
    SyncEmitter* failed = mgr_.genSteps(flushTime, stepGenTime,
                                        clearHistoryTime);
    if (failed) {
        const std::string msg = "Internal error in stepcompress";
        host::StatusMap details;
        auto it = syncemitterToName_.find(failed);
        details.items["queue_name"] =
            it != syncemitterToName_.end()
                ? host::StatusValue(it->second)
                : host::StatusValue();
        details.items["flush_time"] = host::StatusValue(flushTime);
        details.items["step_gen_time"] = host::StatusValue(stepGenTime);
        details.items["last_flush_time"] = host::StatusValue(lastFlushTime_);
        details.items["last_step_gen_time"] = host::StatusValue(lastStepGenTime_);
        details.items["clear_history_time"] =
            host::StatusValue(clearHistoryTime);
        host::EventArgs args;
        args.push_back(host::StatusValue(std::move(details)));
        printer_.invokeShutdown(msg, args);
        throw host::McuError(msg);
    }
    lastFlushTime_ = flushTime;
    lastStepGenTime_ = stepGenTime;
    // Move processed trapq entries to history list, and expire old history
    for (auto* tq : trapqs_)
        tq->finalizeMoves(trapqFreeTime, clearHistoryTime);
}

host::Task<void> MotionQueuing::awaitFlushTime(double wantFlushTime)
{
    int dbgIter = 0;
    while (true) {
        if (lastFlushTime_ >= wantFlushTime || !canPause_)
            co_return;
        const double systime = reactor_.monotonic();
        const double estPrintTime =
            primaryMcu_->estimatedPrintTime(systime);
        const double wait =
            wantFlushTime - kBgflushHighTime - estPrintTime;
        if (wait <= 0.)
            co_return;
        if (std::getenv("HOMING_DEBUG") && ++dbgIter % 20 == 1)
            std::fprintf(stderr,
                         "[awaitFlush] want=%.4f last=%.4f est=%.4f"
                         " wait=%.4f iter=%d\n",
                         wantFlushTime, lastFlushTime_, estPrintTime,
                         wait, dbgIter);
        co_await sleepUntil(reactor_,
                            systime + std::min(1., wait));
    }
}

host::Task<void> MotionQueuing::flushAllSteps()
{
    const double flushTime = needStepGenTime_;
    co_await awaitFlushTime(flushTime);
    advanceFlushTime(flushTime);
}

void MotionQueuing::flushAllStepsSync()
{
    advanceFlushTime(needStepGenTime_);
}

double MotionQueuing::calcStepGenRestart(double estPrintTime) const
{
    const double kinTime =
        std::max(estPrintTime + kMinKinTime, lastStepGenTime_);
    return kinTime + kinFlushDelay_;
}

double MotionQueuing::flushHandler(double eventtime)
{
    try {
        const double estPrintTime =
            primaryMcu_->estimatedPrintTime(eventtime);
        double aggrSgTime = needStepGenTime_ - 2. * kinFlushDelay_;
        if (lastStepGenTime_ < aggrSgTime) {
            // Actively stepping - want more aggressive flushing
            double wantSgTime = estPrintTime + kBgflushSgHighTime;
            const double batchTime =
                kBgflushSgHighTime - kBgflushSgLowTime;
            double nextBatchTime = lastStepGenTime_ + batchTime;
            if (nextBatchTime > estPrintTime) {
                // Improve run-to-run reproducibility by batching from last
                if (nextBatchTime > wantSgTime + 0.005)
                    // Delay flushing until next wakeup
                    nextBatchTime = lastStepGenTime_;
                wantSgTime = nextBatchTime;
            }
            wantSgTime = std::min(wantSgTime, aggrSgTime);
            // Flush motion queues (if needed)
            if (wantSgTime > lastStepGenTime_)
                advanceFlushTime(0., wantSgTime);
        } else {
            // Not stepping (or only step remnants) - relaxed flushing
            double wantFlushTime = estPrintTime + kBgflushHighTime;
            const double maxFlushTime = needFlushTime_ + kBgflushExtraTime;
            wantFlushTime = std::min(wantFlushTime, maxFlushTime);
            // Flush motion queues (if needed)
            if (wantFlushTime > lastFlushTime_)
                advanceFlushTime(wantFlushTime);
        }
        // Reschedule timer
        aggrSgTime = needStepGenTime_ - 2. * kinFlushDelay_;
        if (lastStepGenTime_ < aggrSgTime) {
            return eventtime + (lastStepGenTime_ - kBgflushSgLowTime) -
                   estPrintTime;
        }
        doKickFlushTimer_ = true;
        const double maxFlushTime = needFlushTime_ + kBgflushExtraTime;
        if (lastFlushTime_ >= maxFlushTime)
            return host::Reactor::NEVER;
        return eventtime + (lastFlushTime_ - kBgflushLowTime) -
               estPrintTime;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "Exception in flush_handler: %s\n",
                     e.what());
        printer_.invokeShutdown("Exception in flush_handler");
        return host::Reactor::NEVER;
    } catch (...) {
        std::fprintf(stderr, "Exception in flush_handler\n");
        printer_.invokeShutdown("Exception in flush_handler");
        return host::Reactor::NEVER;
    }
}

double MotionQueuing::flushHandlerDebug(double eventtime)
{
    // Use custom flushing code when in batch output mode
    try {
        const double fauxTime = needFlushTime_ - 1.5;
        const double batchTime =
            kBgflushSgHighTime - kBgflushSgLowTime;
        double flushCount = 0.;
        while (lastStepGenTime_ < fauxTime) {
            double target = lastStepGenTime_ + batchTime;
            if (flushCount > 100. && fauxTime > target)
                target += static_cast<int>((fauxTime - target) / batchTime) *
                         batchTime;
            advanceFlushTime(0., target);
            flushCount += 1.;
        }
        if (flushCount)
            return host::Reactor::NOW;
        advanceFlushTime(needFlushTime_ + kBgflushExtraTime);
        doKickFlushTimer_ = true;
        return host::Reactor::NEVER;
    } catch (...) {
        std::fprintf(stderr, "Exception in flush_handler_debug\n");
        printer_.invokeShutdown("Exception in flush_handler_debug");
        return host::Reactor::NEVER;
    }
}

void MotionQueuing::noteMcuMovequeueActivity(double mqTime,
                                             bool isStepGen)
{
    if (isStepGen) {
        mqTime += kinFlushDelay_;
        needStepGenTime_ = std::max(needStepGenTime_, mqTime);
    }
    needFlushTime_ = std::max(needFlushTime_, mqTime);
    if (doKickFlushTimer_) {
        doKickFlushTimer_ = false;
        reactor_.updateTimer(flushTimer_, host::Reactor::NOW);
    }
}

// -- "Drip" timing --------------------------------------------------------------

host::Task<void> MotionQueuing::dripUpdateTime(
    double startTime, double endTime, DripCompletion& dripCompletion)
{
    dripStartTimes_.push_back(startTime);
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr,
                     "[drip] awaitFlushTime start=%.4f end=%.4f\n",
                     startTime, endTime);
    co_await awaitFlushTime(startTime);
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[drip] awaitFlushTime done\n");
    // Disable background flushing from timer
    reactor_.updateTimer(flushTimer_, host::Reactor::NEVER);
    doKickFlushTimer_ = false;
    advanceFlushTime(startTime - kSdsCheckTime, startTime);
    // Flush in segments until drip_completion signal
    double flushTime = startTime;
    while (flushTime < endTime) {
        if (dripCompletion.test())
            break;
        const double curtime = reactor_.monotonic();
        const double estPrintTime =
            primaryMcu_->estimatedPrintTime(curtime);
        const double waitTime = flushTime - estPrintTime - kDripTime;
        if (waitTime > 0. && canPause_) {
            // Pause before sending more steps
            co_await dripCompletion.wait(curtime + waitTime);
            continue;
        }
        flushTime = std::min(flushTime + kDripSegmentTime, endTime);
        noteMcuMovequeueActivity(flushTime);
        advanceFlushTime(flushTime - kSdsCheckTime, flushTime);
    }
    if (std::getenv("HOMING_DEBUG"))
        std::fprintf(stderr, "[drip] loop exit flushTime=%.4f end=%.4f"
                     " drip=%d\n", flushTime, endTime,
                     dripCompletion.test() ? 1 : 0);
    // Restore background flushing
    reactor_.updateTimer(flushTimer_, host::Reactor::NOW);
    advanceFlushTime(flushTime + kinFlushDelay_);
    auto it = std::find(dripStartTimes_.begin(), dripStartTimes_.end(),
                        startTime);
    if (it != dripStartTimes_.end())
        dripStartTimes_.erase(it);
}

std::optional<double> MotionQueuing::checkDripTiming() const
{
    if (dripStartTimes_.empty())
        return std::nullopt;
    return *std::min_element(dripStartTimes_.begin(),
                             dripStartTimes_.end());
}

} // namespace tether::klipper::motion
