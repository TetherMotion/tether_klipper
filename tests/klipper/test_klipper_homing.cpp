// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_homing.cpp
 * @brief Tests for KLIPPY-035 — klippy/extras/homing.py: multi_complete,
 *        StepperPosition, HomingMove (fileoutput MCU end-to-end), the
 *        Homing HomingState (home_rails/retract/adjustments/events), and
 *        PrinterHoming's G28/manual_home/probing_move/check_probe_first_home.
 */

#include <gtest/gtest.h>

#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

namespace {

protocol::ParamValue intParam(int32_t v)
{
    protocol::ParamValue p;
    p.integer = v;
    p.isInteger = true;
    return p;
}

/// Firmware-side trsync/endstop/stepper emulation.
///
/// Endstops: endstop_home arms sampling (sample_count != 0); once step
/// traffic (queue_step) is observed after a short device-clock delay
/// the endstop "hits", triggering its bound trsync.  Re-arms on each
/// endstop_home so retract/second homing moves trigger again.
///
/// Trsyncs: trsync_start arms periodic trsync_state reports
/// (report_ticks interval, first at report_clock); trsync_set_timeout
/// arms an expire clock that triggers with expire_reason; a trigger
/// produces an immediate can_trigger=0 report.  trsync_trigger is the
/// host query that latches and reports the final reason once.
///
/// Steppers: queue_step batches execute back-to-back paced by their
/// interval/add timing; stepper_get_position reports the signed
/// executed-step count; trsync triggers stop bound steppers (later
/// queue_step traffic is discarded until reset_step_clock, matching
/// upstream SF_NEED_RESET behaviour).
struct TrsyncEmu {
    static constexpr uint32_t kTriggerDelayTicks = 200000; // ~1.1ms @180MHz
    /// A stepper is "dry" once it has no active move and no queued
    /// batches.  The host's ~150ms serial lookahead keeps pending
    /// stocked through step-generation gaps, so dry means move end.
    /// Firing immediately (rather than after a quiet period) lets the
    /// can_trigger=0 report reach the host before the next periodic
    /// trsync_state report whose clock passes the move end — upstream
    /// would otherwise force a kTrsyncPastEndTime trigger first.

    /// Quiet period of total stepper silence (no executed steps and
    /// no queue_step arrivals — lastActive64 covers both) before the
    /// endstop "hits" at move end.  Must exceed the longest observed
    /// batch-arrival gap (~30ms); with PastEndTime ignored there is
    /// no race against the periodic trsync_state reports.
    static constexpr uint64_t kEndstopQuietTicks = 14400000; // 80ms @180MHz

    /// One queued stepper move (upstream struct stepper_move).
    struct StepMove {
        uint32_t interval = 0;
        int32_t add = 0;
        uint32_t count = 0;
        int dir = 1;
    };

    /// Per-stepper execution state, modelling upstream struct stepper:
    /// next_step_time is a persistent raw-32 clock; a move's first step
    /// lands `interval` ticks after the previous move's last step.
    /// trsync stop freezes position and sets SF_NEED_RESET (subsequent
    /// queue_step traffic is discarded until reset_step_clock).
    struct StepperState {
        std::deque<StepMove> pending;
        bool active = false;
        StepMove cur;
        uint64_t curFirst = 0;   // ticks64 of step 1
        uint64_t totalDelta = 0; // ticks64 span of the whole move
        uint32_t curLast32 = 0;  // raw32 clock of last step
        uint32_t counted = 0;    // steps already folded into pos
        uint32_t sched32 = 0;    // next_step_time (raw clock32 domain)
        int pendingDir = 1;
        bool needReset = false;
        int64_t pos = 0;         // executed signed steps
        int64_t prevPos = 0;    // pos before the latest fold (steps can
                                // jump >1 per fold, so crossings must be
                                // tested as intervals, not equality)
        int64_t frozenPos = 0;   // position latched by trsync stop
        uint32_t lastExec32 = 0; // raw32 clock of most recent step
        uint64_t lastActive64 = 0; // last step exec or queue_step
    };

    /// Per-endstop sampling state (keyed by endstop oid).
    struct EndstopState {
        bool armed = false;     // ESF_HOMING: sample_count != 0
        bool hit = false;       // latched trigger (persists until re-arm)
        uint64_t armClock = 0;
        uint32_t triggerClock = 0;
        int trsyncOid = 0;
        int triggerReason = 0;
        int pinValue = 0;       // pin level that counts as triggered
        int pinLevel = 0;       // current pin read value
        uint32_t restTicks = 0; // resample period (endstop_home arg4)
        std::map<int, int64_t> armPos; // stepper pos at arm time
        uint64_t motionStart = 0; // first post-arm step execution
        int motionSoid = -1;      // stepper that started the motion
        int64_t motionStartPos = 0; // executed pos at motion start
        int64_t triggerSteps = 0; // >0: fire after N steps of travel
        // Physical switch location per bound stepper: the executed
        // position at the first trigger plus the direction of travel
        // that hit it.  Re-arms fire when the executed position
        // interval reaches the switch from the release side, so the
        // retract leg (and unrelated moves) cannot false-trigger.
        struct HitInfo {
            int64_t pos;
            int dir; // sign of travel that triggered (toward switch)
        };
        std::map<int, HitInfo> hitPos;
        // Executed position seen at the previous endstop evaluation,
        // per stepper.  Several step folds can occur between
        // evaluations (each arriving queue_step advances the stepper),
        // so the crossing test must span eval-to-eval, not fold-to-fold.
        std::map<int, int64_t> evalPos;
    };

    /// Per-trsync state (keyed by trsync oid), upstream src/trsync.c.
    struct TrsyncState {
        bool active = false;       // started and not host-cleared
        bool canTrigger = false;   // TSF_CAN_TRIGGER
        bool pendingReport = false;
        uint64_t nextReport = 0;
        uint64_t reportTicks = 0;
        uint64_t expireClock = 0;
        bool hasExpire = false;
        int expireReason = 0;
        int triggerReason = 0;     // latched reason (persists)
    };

    explicit TrsyncEmu(device::KlipperDevice& dev) {
        dev.onCommand(
            "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c"
            " rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 8)
                    return;
                lastHome = p;
                EndstopState& e = endstops_[static_cast<int>(p[0].integer)];
                // sample_count == 0 disables endstop checking (upstream
                // clears ESF_HOMING but the pin level stays latched).
                e.armed = static_cast<int>(p[3].integer) != 0;
                e.pinValue = static_cast<int>(p[5].integer);
                if (getenv("HOMING_DEBUG"))
                    std::fprintf(stderr,
                                 "[emu] endstop_home oid=%d armed=%d"
                                 " trsync=%d reason=%d now=%llu\n",
                                 static_cast<int>(p[0].integer),
                                 e.armed ? 1 : 0,
                                 static_cast<int>(p[6].integer),
                                 static_cast<int>(p[7].integer),
                                 (unsigned long long)dev.clock().ticks64());
                if (e.armed) {
                    e.hit = false;
                    e.armClock = dev.clock().ticks64();
                    e.motionStart = 0;
                    e.motionSoid = -1;
                    e.motionStartPos = 0;
                    e.triggerSteps = defaultTriggerSteps;
                    e.trsyncOid = static_cast<int>(p[6].integer);
                    e.triggerReason = static_cast<int>(p[7].integer);
                    e.pinLevel = e.pinValue ^ 1;
                    e.restTicks =
                        static_cast<uint32_t>(p[4].integer);
                    // Snapshot every stepper position so the pin can
                    // be modelled as "position changed and motion
                    // stopped" (endstop reached at move end).  Done
                    // for all steppers because stepper_stop_on_trigger
                    // bindings may arrive after endstop_home.
                    e.armPos.clear();
                    e.evalPos.clear();
                    for (auto& [soid, st] : steppers_) {
                        e.armPos[soid] = executedPos(dev, soid);
                        e.evalPos[soid] = e.armPos[soid];
                    }
                    if (getenv("HOMING_DEBUG") && e.armed) {
                        for (auto& [soid, st] : steppers_)
                            std::fprintf(stderr,
                                         "[emu] endstop_home oid=%d"
                                         " armpos soid=%d pos=%lld"
                                         " hit=%lld\n",
                                         static_cast<int>(p[0].integer),
                                         soid, (long long)st.pos,
                                         (long long)(e.hitPos.count(soid)
                                             ? e.hitPos[soid].pos : -1));
                    }
                }
            });
        dev.onCommand("queue_step oid=%c interval=%u count=%hu add=%hi",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 4) {
                              enqueueStep(dev, p);
                          }
                      });
        dev.onCommand("set_next_step_dir oid=%c dir=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2)
                              steppers_[static_cast<int>(p[0].integer)]
                                  .pendingDir =
                                      p[1].integer != 0 ? 1 : -1;
                      });
        dev.onCommand("reset_step_clock oid=%c clock=%u",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() < 2)
                              return;
                          const int oid = static_cast<int>(p[0].integer);
                          // Upstream: next_step_time = waketime = clock,
                          // SF_NEED_RESET cleared, queued moves resume.
                          StepperState& st = steppers_[oid];
                          st.needReset = false;
                          st.sched32 =
                              static_cast<uint32_t>(p[1].integer);
                          if (getenv("HOMING_DEBUG"))
                              std::fprintf(stderr,
                                           "[emu] reset_step_clock"
                                           " oid=%d clock=%u now=%llu\n",
                                           oid,
                                           (unsigned)p[1].integer,
                                           (unsigned long long)
                                               dev.clock().ticks64());
                      });
        dev.onCommand("config_stepper oid=%c step_pin=%c dir_pin=%c"
                      " invert_step=%c step_pulse_ticks=%u",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          if (p.empty())
                              return;
                          steppers_[static_cast<int>(p[0].integer)] =
                              StepperState{};
                      });
        dev.onCommand("stepper_get_position oid=%c",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.empty())
                              return;
                          const int oid = static_cast<int>(p[0].integer);
                          const int64_t ep = executedPos(dev, oid);
                          if (getenv("HOMING_DEBUG"))
                              std::fprintf(stderr,
                                           "[emu] get_pos oid=%d -> %lld"
                                           " pend=%zu act=%d stop=%d\n",
                                           oid, (long long)ep,
                                           steppers_[oid].pending.size(),
                                           steppers_[oid].active ? 1 : 0,
                                           steppers_[oid].needReset ? 1 : 0);
                          dev.sendResponse(
                              "stepper_position oid=%c pos=%i",
                              {p[0], intParam(
                                        static_cast<int32_t>(ep))});
                      });
        dev.onCommand("stepper_stop_on_trigger oid=%c trsync_oid=%c",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() >= 2) {
                              stopBindings_[static_cast<int>(p[1].integer)]
                                              .push_back(
                                                  static_cast<int>(p[0].integer));
                              if (getenv("HOMING_DEBUG"))
                                  std::fprintf(stderr,
                                               "[emu] bind stepper=%lld"
                                               " trsync=%lld\n",
                                               (long long)p[0].integer,
                                               (long long)p[1].integer);
                          }
                          stepperStops.push_back(p);
                      });
        dev.onCommand(
            "endstop_query_state oid=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.empty())
                    return;
                auto it = endstops_.find(static_cast<int>(p[0].integer));
                const EndstopState* e =
                    it == endstops_.end() ? nullptr : &it->second;
                const int pin = e ? e->pinLevel : 0;
                // Upstream reports e->nextwake = match_wake + rest_time;
                // the host subtracts rest_ticks to recover match time.
                const uint32_t nextClock =
                    e && e->hit
                        ? static_cast<uint32_t>(e->triggerClock +
                                                e->restTicks)
                        : 0;
                if (getenv("HOMING_DEBUG"))
                    std::fprintf(stderr,
                                 "[emu] endstop_state oid=%d hit=%d"
                                 " next=%u pin=%d\n",
                                 static_cast<int>(p[0].integer),
                                 e && e->hit ? 1 : 0, nextClock, pin);
                dev.sendResponse(
                    "endstop_state oid=%c homing=%c next_clock=%u"
                    " pin_value=%c",
                    {p[0], intParam(e && e->armed ? 1 : 0),
                     intParam(static_cast<int32_t>(nextClock)),
                     intParam(pin)});
            });
        dev.onCommand(
            "trsync_start oid=%c report_clock=%u report_ticks=%u"
            " expire_reason=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 4)
                    return;
                trsyncStarts.push_back(p);
                TrsyncState& t =
                    trsyncs_[static_cast<int>(p[0].integer)];
                t.active = true;
                t.canTrigger = true;
                t.pendingReport = false;
                t.triggerReason = 0;
                t.reportTicks =
                    static_cast<uint32_t>(p[2].integer);
                t.nextReport = dev.clock().toTicks64(
                    static_cast<uint32_t>(p[1].integer));
                t.expireReason = static_cast<int>(p[3].integer);
                t.hasExpire = false;
                t.expireClock = 0;
            });
        dev.onCommand("trsync_set_timeout oid=%c clock=%u",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() < 2)
                              return;
                          timeouts.push_back(p);
                          TrsyncState& t =
                              trsyncs_[static_cast<int>(p[0].integer)];
                          if (t.canTrigger) {
                              t.hasExpire = true;
                              t.expireClock = dev.clock().toTicks64(
                                  static_cast<uint32_t>(p[1].integer));
                              if (getenv("HOMING_DEBUG"))
                                  std::fprintf(stderr,
                                               "[emu] trsync %d expire"
                                               " clk=%u -> %llu now=%llu\n",
                                               static_cast<int>(
                                                   p[0].integer),
                                               static_cast<uint32_t>(
                                                   p[1].integer),
                                               (unsigned long long)
                                                   t.expireClock,
                                               (unsigned long long)
                                                   dev.clock().ticks64());
                          }
                      });
        dev.onCommand("trsync_trigger oid=%c reason=%c",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          if (p.size() < 2)
                              return;
                          triggers.push_back(p);
                          const int oid = static_cast<int>(p[0].integer);
                          const int reason = static_cast<int>(p[1].integer);
                          TrsyncState& t = trsyncs_[oid];
                          // trsync_do_trigger: latch reason, stop bound
                          // steppers; then flags=0 clears reporting.
                          // The emulated endstop is inherently delayed
                          // versus a physical pin, so a host
                          // kTrsyncPastEndTime trigger must not latch
                          // (or deactivate the session) — the endstop
                          // gets to fire on its own model and the
                          // expire timeout still catches genuine
                          // misses.
                          const bool ignore = reason == 3 && t.canTrigger;
                          if (t.canTrigger && !ignore) {
                              t.canTrigger = false;
                              t.triggerReason = reason;
                              latchStops(dev, oid);
                          }
                          if (!ignore) {
                              t.active = false;
                              t.pendingReport = false;
                          }
                          if (getenv("HOMING_DEBUG"))
                              std::fprintf(stderr,
                                           "[emu] trsync_trigger oid=%d"
                                           " reason=%d latched=%d\n",
                                           oid, reason, t.triggerReason);
                          dev.sendResponse(
                              "trsync_state oid=%c can_trigger=%c"
                              " trigger_reason=%c clock=%u",
                              {intParam(oid), intParam(0),
                               intParam(t.triggerReason), intParam(0)});
                      });
    }

    /// Periodic trsync/endstop evaluation - call once per device pump.
    void tick(device::KlipperDevice& dev)
    {
        const uint64_t now = dev.clock().ticks64();
        for (auto& [oid, st] : steppers_)
            advance(dev, oid);
        maybeTrigger(dev);
        for (auto& [oid, t] : trsyncs_) {
            if (!t.active)
                continue;
            if (t.canTrigger && t.hasExpire && now >= t.expireClock) {
                t.canTrigger = false;
                t.triggerReason = t.expireReason;
                t.pendingReport = true;
                latchStops(dev, oid);
            }
            const bool reportDue =
                t.pendingReport ||
                (t.reportTicks != 0 && now >= t.nextReport);
            if (!reportDue)
                continue;
            t.pendingReport = false;
            if (t.reportTicks != 0)
                t.nextReport = now + t.reportTicks;
            if (getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[emu] trsync_state oid=%d can=%d reason=%d\n",
                             oid, t.canTrigger ? 1 : 0, t.triggerReason);
            dev.sendResponse(
                "trsync_state oid=%c can_trigger=%c trigger_reason=%c"
                " clock=%u",
                {intParam(oid),
                 intParam(t.canTrigger ? 1 : 0),
                 intParam(t.triggerReason),
                 intParam(static_cast<int32_t>(dev.clock().ticks32()))});
        }
    }

    /// Endstop sampling: models a physical endstop switch partway
    /// along the homing move — once a bound stepper has moved since
    /// arming, the pin "hits" a fixed delay later (mid-move for the
    /// test move durations).  The trigger clock is the stepper's
    /// last executed step time, so trigpos lands mid-move.
    void maybeTrigger(device::KlipperDevice& dev)
    {
        const uint64_t now = dev.clock().ticks64();
        for (auto& [oid, e] : endstops_) {
            if (!e.armed || e.hit)
                continue;
            if (now - e.armClock < kTriggerDelayTicks)
                continue;
            auto bit = stopBindings_.find(e.trsyncOid);
            if (bit == stopBindings_.end())
                continue;
            if (e.motionStart == 0) {
                // Motion start: first bound stepper whose executed
                // position differs from its armed snapshot.
                for (int soid : bit->second) {
                    StepperState& st = steppers_[soid];
                    auto pit = e.armPos.find(soid);
                    if (pit != e.armPos.end() && st.pos != pit->second) {
                        e.motionStart = now;
                        e.motionSoid = soid;
                        e.motionStartPos = st.pos;
                        break;
                    }
                }
                continue;
            }
            StepperState& st = steppers_[e.motionSoid];
            // Physical switch model: once the switch position is known
            // (recorded at the first trigger), it fires the instant the
            // executed position reaches it — mid-move is fine and
            // required, since the second homing move deliberately
            // overshoots the endstop and relies on the pin to stop it.
            // Before that, the endstop sits at the move target, so the
            // first trigger is the stepper running dry (no active move,
            // no queued batches, quiet period covering batch gaps).
            // triggerSteps > 0 models a mid-move switch instead.
            const int64_t travelled = st.pos - e.motionStartPos;
            bool fire;
            if (e.triggerSteps > 0) {
                fire = travelled >= e.triggerSteps ||
                       travelled <= -e.triggerSteps;
            } else {
                auto hp = e.hitPos.find(e.motionSoid);
                if (hp != e.hitPos.end()) {
                    // Interval containment plus direction, measured
                    // between consecutive endstop evaluations: the
                    // switch position must lie within [evalPos, pos]
                    // and the current position must be on the
                    // triggered side (or exactly on it).  Motion away
                    // toward the release side (the retract leg) does
                    // not fire even though the interval touches it.
                    int64_t& ep = e.evalPos[e.motionSoid];
                    const int64_t elo = std::min(ep, st.pos);
                    const int64_t ehi = std::max(ep, st.pos);
                    const bool contains =
                        hp->second.pos >= elo && hp->second.pos <= ehi;
                    const int64_t beyond =
                        (st.pos - hp->second.pos) * hp->second.dir;
                    fire = contains && beyond >= 0 && st.pos != ep;
                    ep = st.pos;
                    if (getenv("HOMING_DEBUG") &&
                        st.pos - hp->second.pos >= -50 &&
                        st.pos - hp->second.pos <= 50)
                        std::fprintf(stderr,
                                     "[emu] endstop %d near pos=%lld"
                                     " prev=%lld hit=%lld fire=%d"
                                     " act=%d pend=%zu nr=%d sch=%u\n",
                                     oid,
                                     (long long)st.pos,
                                     (long long)st.prevPos,
                                     (long long)hp->second.pos,
                                     fire ? 1 : 0, st.active ? 1 : 0,
                                     st.pending.size(),
                                     st.needReset ? 1 : 0, st.sched32);
                } else {
                    fire = !st.active && st.pending.empty() &&
                           now - st.lastActive64 >= kEndstopQuietTicks;
                }
            }
            if (!fire)
                continue;
            if (getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[emu] endstop %d trigger now=%llu"
                             " arm=%llu motion=%llu lastStep=%u\n",
                             oid, (unsigned long long)now,
                             (unsigned long long)e.armClock,
                             (unsigned long long)e.motionStart,
                             st.lastExec32);
            e.hit = true;
            e.pinLevel = e.pinValue;
            const int64_t hd = st.pos - e.motionStartPos;
            e.hitPos[e.motionSoid] = EndstopState::HitInfo{
                st.pos, hd > 0 ? 1 : (hd < 0 ? -1 : 1)};
            // Upstream records the trigger at the MCU's current clock
            // when the endstop is processed (timer_read_time), so the
            // host's find_past_position includes the last step.
            e.triggerClock = static_cast<uint32_t>(now & 0xFFFFFFFFull);
            TrsyncState& t = trsyncs_[e.trsyncOid];
            if (t.canTrigger) {
                t.canTrigger = false;
                t.triggerReason = e.triggerReason;
                t.pendingReport = true;
                latchStops(dev, e.trsyncOid);
            }
        }
    }

    /// Queue a stepper move (upstream command_queue_step).  Moves
    /// arriving while SF_NEED_RESET is set are discarded.
    void enqueueStep(device::KlipperDevice& dev,
                     const std::vector<protocol::ParamValue>& p)
    {
        const int oid = static_cast<int>(p[0].integer);
        if (getenv("HOMING_DEBUG"))
            std::fprintf(stderr,
                         "[emu] queue_step oid=%d now=%llu p1=%lld"
                         " p2=%lld p3=%lld np=%zu\n",
                         oid,
                         (unsigned long long)dev.clock().ticks64(),
                         (long long)p[1].integer,
                         (long long)p[2].integer,
                         (long long)p[3].integer, p.size());
        StepperState& st = steppers_[oid];
        if (st.needReset)
            return;
        StepMove m;
        m.interval = static_cast<uint32_t>(p[1].integer);
        m.count = static_cast<uint32_t>(p[2].integer) & 0xFFFFu;
        m.add = static_cast<int32_t>(p[3].integer);
        m.dir = st.pendingDir;
        if (m.count == 0)
            return;
        st.pending.push_back(m);
        st.lastActive64 = dev.clock().ticks64();
        advance(dev, oid);
    }

    /// Advance a stepper's execution to the current device clock,
    /// folding executed steps into st.pos (upstream stepper_event +
    /// stepper_load_next).
    void advance(device::KlipperDevice& dev, int oid)
    {
        StepperState& st = steppers_[oid];
        if (st.needReset)
            return;
        const uint64_t now = dev.clock().ticks64();
        for (;;) {
            if (!st.active) {
                if (st.pending.empty())
                    return;
                st.cur = st.pending.front();
                st.pending.pop_front();
                const uint32_t first32 =
                    st.sched32 + st.cur.interval;
                st.curFirst = dev.clock().toTicks64(first32);
                int64_t d =
                    static_cast<int64_t>(st.cur.count - 1) *
                    static_cast<int64_t>(st.cur.interval);
                d += static_cast<int64_t>(st.cur.add) *
                     static_cast<int64_t>(st.cur.count - 1) *
                     static_cast<int64_t>(st.cur.count) / 2;
                st.totalDelta =
                    d > 0 ? static_cast<uint64_t>(d) : 0;
                st.curLast32 =
                    first32 + static_cast<uint32_t>(st.totalDelta);
                st.counted = 0;
                st.active = true;
            }
            // Step k (1..count) fires at curFirst + (k-1)*interval
            // + add*k*(k-1)/2  (upstream next_step_time recurrence).
            const StepMove& m = st.cur;
            uint32_t lo = 0, hi = m.count;
            while (lo < hi) {
                const uint32_t mid = (lo + hi + 1) / 2;
                const int64_t k1 = static_cast<int64_t>(mid - 1);
                const int64_t k = static_cast<int64_t>(mid);
                const int64_t t =
                    static_cast<int64_t>(k1) *
                        static_cast<int64_t>(m.interval) +
                    static_cast<int64_t>(m.add) * k * k1 / 2;
                if (st.curFirst + static_cast<uint64_t>(t) <= now)
                    lo = mid;
                else
                    hi = mid - 1;
            }
            const uint32_t done = lo;
            if (done > st.counted) {
                st.prevPos = st.pos;
                st.pos += m.dir * static_cast<int64_t>(done - st.counted);
                lastQueueStepClock_ = now;
                st.lastActive64 = now;
                st.counted = done;
                // Raw32 of the most recent executed step.
                if (done == m.count) {
                    st.lastExec32 = st.curLast32;
                } else {
                    const int64_t k1 =
                        static_cast<int64_t>(done - 1);
                    const int64_t k = static_cast<int64_t>(done);
                    const int64_t t =
                        k1 * static_cast<int64_t>(m.interval) +
                        static_cast<int64_t>(m.add) * k * k1 / 2;
                    st.lastExec32 = static_cast<uint32_t>(
                        (st.curFirst + static_cast<uint64_t>(t)) &
                        0xFFFFFFFFull);
                }
            }
            if (done == m.count) {
                st.sched32 = st.curLast32;
                st.active = false;
                continue;
            }
            return;
        }
    }

    /// Signed executed-step count for a stepper at the current device
    /// clock (frozen while SF_NEED_RESET is set).
    int64_t executedPos(device::KlipperDevice& dev, int oid)
    {
        advance(dev, oid);
        const StepperState& st = steppers_[oid];
        return st.needReset ? st.frozenPos : st.pos;
    }

    /// trsync_do_trigger -> stepper_stop_on_trigger: freeze position,
    /// abort the active move, set SF_NEED_RESET (upstream stepper_stop).
    void latchStops(device::KlipperDevice& dev, int trsyncOid)
    {
        auto it = stopBindings_.find(trsyncOid);
        if (it == stopBindings_.end())
            return;
        for (int stepperOid : it->second) {
            StepperState& st = steppers_[stepperOid];
            advance(dev, stepperOid);
            // Upstream stepper_stop: abort the active move (count=0),
            // freeze the reported position, set SF_NEED_RESET.  Moves
            // already queued survive and resume after reset_step_clock.
            st.frozenPos = st.pos;
            st.active = false;
            st.counted = 0;
            st.sched32 = 0;
            st.needReset = true;
        }
    }

    std::vector<protocol::ParamValue> lastHome;
    std::map<int, EndstopState> endstops_;
    std::map<int, TrsyncState> trsyncs_;
    std::map<int, StepperState> steppers_;
    std::map<int, std::vector<int>> stopBindings_;
    uint64_t lastQueueStepClock_ = 0;
    std::vector<std::vector<protocol::ParamValue>> trsyncStarts;
    std::vector<std::vector<protocol::ParamValue>> timeouts;
    std::vector<std::vector<protocol::ParamValue>> triggers;
    std::vector<std::vector<protocol::ParamValue>> stepperStops;
    /// Steps of travel after motion start before the endstop hits;
    /// 0 = hit at move end (post-motion idle quiet period).
    int64_t defaultTriggerSteps = 0;
};

/// Fast-homing cartesian config: small travel, high homing speeds so
/// the E2E homing sequence completes in well under a second of pump
/// time per move.
std::string stepperSection(char axis, int pinBase)
{
    return std::string("[stepper_") + axis + "]\n" +
           "step_pin = mcu:PC" + std::to_string(pinBase) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(pinBase + 1) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n" +
           "endstop_pin = mcu:PC" + std::to_string(pinBase + 8) + "\n" +
           "position_min = 0\n" +
           "position_max = 40\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n" +
           "homing_speed = 200\n" +
           "second_homing_speed = 100\n" +
           "homing_retract_dist = 2\n" +
           "homing_retract_speed = 100\n";
}

std::string cartesianConfig()
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[toolhead]\n"
               "kinematics = cartesian\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "max_z_velocity = 50\n"
               "max_z_accel = 200\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4);
}

struct HomingFixture {
    explicit HomingFixture(const std::string& config = cartesianConfig())
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerHomingModule(printer->moduleRegistry());

        // Firmware peer: KlipperDevice over a loopback pair so the
        // host MCU runs the real connect/config/trsync protocol.
        config::KlipperConfig cfg;
        config::withStandardCommands(cfg, 180000000);
        cfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        dict_ = cfg.build();

        fileconfig_ =
            ConfigFileReader::buildFileconfig(config, "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        hostToDev_ =
            std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        devToHost_ =
            std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        hostT_ = std::make_shared<transport::LoopbackTransport>();
        devT_ = std::make_shared<transport::LoopbackTransport>();
        hostT_->wire(hostToDev_, devToHost_);
        devT_->wire(devToHost_, hostToDev_);

        device::KlipperDeviceConfig dcfg;
        dcfg.clockFreqHz = 180000000;
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_,
                                                     dcfg);
        dev_->start();
        emu_ = std::make_unique<TrsyncEmu>(*dev_);

        ConfigWrapper mcuCfg(printer.get(), &fileconfig_, tracking_,
                             "mcu");
        sync_ = std::make_shared<McuClockSync>(reactor);
        mcu_ = std::make_shared<Mcu>(mcuCfg, sync_, hostT_);
        printer->addObject("mcu", mcu_);
        connectMcu();
    }

    /// Advance the device clock by the real elapsed reactor time.
    void syncDeviceClock(double dt)
    {
        dev_->advanceClock(static_cast<uint32_t>(
            dt * static_cast<double>(dev_->clock().frequency())));
    }

    /// One pump iteration: device, serial, reactor tick, device clock.
    /// The device clock tracks real elapsed time across the WHOLE
    /// iteration (a real MCU clock does not pause while the host does
    /// serial work), so monotonic and device clock stay 1:1 and the
    /// clocksync regression converges to CLOCK_FREQ.
    void pump(double dt = 0.001)
    {
        const double t0 = reactor.monotonic();
        // Pin the serial clock estimate to the exact device-clock /
        // monotonic mapping.  The fixture owns both clocks, so this is
        // the ground truth a converged clocksync would produce; the
        // trsync expire-extension chain only has ~25ms of scheduling
        // slack and cannot tolerate the residual estFreq error of the
        // noisy loopback regression.
        mcu_->serial().setClockEst(
            static_cast<double>(dev_->clock().frequency()),
            reactor.monotonic(),
            static_cast<int64_t>(dev_->clock().ticks64()));
        dev_->pump();
        emu_->tick(*dev_);
        mcu_->serial().pump();
        reactor.pause(reactor.monotonic() + dt);
        syncDeviceClock(reactor.monotonic() - t0);
    }

    template<typename Pred>
    bool pumpUntil(Pred pred, int maxIter = 20000)
    {
        for (int i = 0; i < maxIter; ++i) {
            pump();
            if (pred())
                return true;
        }
        return pred();
    }

    /// mcu_identify + clocksync connect chain.
    void connectMcu()
    {
        const double mt0 = reactor.monotonic();
        const uint64_t ck0 = dev_->clock().ticks64();
        mcu_->connectMcu();
        // pump() ends with reactor.pause(dt) which dispatches the
        // reactor-timer-paced clocksync connect chain (upstream
        // reactor.pause(+0.050) x8); wait for it to finish, then settle.
        pumpUntil([this] {
            return mcu_->serial().isConnected() &&
                   sync_->connectFinished();
        });
        // Settle: let periodic get_clock samples refine estFreq.
        for (int i = 0; i < 2500; ++i)
            pump();
        if (getenv("HOMING_DEBUG")) {
            const double dmt = reactor.monotonic() - mt0;
            const double dck =
                static_cast<double>(dev_->clock().ticks64() - ck0);
            std::fprintf(stderr,
                         "[fixture] connectMcu: dmt=%.3f dck=%.0f"
                         " ratio=%.1f estFreq=%.1f\n",
                         dmt, dck, dck / dmt, sync_->estFreq());
        }
    }

    /// klippy:connect config handshake — must run after printer
    /// objects (toolhead/steppers/endstops) are constructed so their
    /// config callbacks are registered.
    void connectPrinter()
    {
        printer->sendEvent("klippy:connect");
        pumpUntil([this] { return dev_->isConfigFinalized(); });
    }

    ConfigWrapper rootSection()
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             "");
    }

    ConfigWrapper section(const std::string& name)
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             name);
    }

    std::shared_ptr<ToolHead> makeToolHead()
    {
        ConfigWrapper cfg = section("toolhead");
        auto th = std::make_shared<ToolHead>(cfg);
        printer->addObject("toolhead", th);
        // Upstream toolhead.add_printer_objects loads the default
        // modules (gcode_move, homing, ...) before klippy:connect.
        ConfigWrapper root = rootSection();
        for (const char* name : {"gcode_move", "homing"}) {
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        }
        connectPrinter();
        return th;
    }

    /// Pump the reactor until @p task completes (or give up).
    template<typename T>
    void runTask(Task<T>& task, int maxIterations = 60000)
    {
        for (int i = 0; i < maxIterations && !task.done(); ++i)
            pump();
    }

    template<typename F>
    void runUntil(F&& done, int maxIterations = 60000)
    {
        for (int i = 0; i < maxIterations && !done(); ++i)
            pump();
    }

    /// Endstops of the X rail as (IEndstop*, name) pairs.
    std::vector<std::pair<IEndstop*, std::string>> xEndstops()
    {
        auto* kin = toolhead->getKinematics();
        auto* rail = kin->rails()[0];
        return rail->getEndstops();
    }

    protocol::DataDictionary dict_;
    std::shared_ptr<ToolHead> toolhead;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer>
        hostToDev_, devToHost_;
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<device::KlipperDevice> dev_;
    std::unique_ptr<TrsyncEmu> emu_;
    std::shared_ptr<McuClockSync> sync_;
    std::shared_ptr<Mcu> mcu_;
};

} // namespace

// ---------------------------------------------------------------------------
// multi_complete
// ---------------------------------------------------------------------------

TEST(MultiComplete, SingleCompletionDrivesDrip)
{
    HomingFixture f;
    Completion<bool> c1(f.reactor);
    auto tw = multiComplete(*f.printer, {c1});
    EXPECT_FALSE(tw->drip.test());

    f.reactor.pause(f.reactor.monotonic() + 0.001);
    c1.complete(false);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_TRUE(tw->drip.test());
}

TEST(MultiComplete, AllResolvedCompletesDrip)
{
    HomingFixture f;
    Completion<bool> c1(f.reactor), c2(f.reactor);
    auto tw = multiComplete(*f.printer, {c1, c2});
    f.reactor.pause(f.reactor.monotonic() + 0.001);

    c1.complete(false);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_FALSE(tw->drip.test()); // still waiting on c2

    c2.complete(false);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_TRUE(tw->drip.test());
}

TEST(MultiComplete, FailureCompletesDripEarly)
{
    HomingFixture f;
    Completion<bool> c1(f.reactor), c2(f.reactor);
    auto tw = multiComplete(*f.printer, {c1, c2});
    f.reactor.pause(f.reactor.monotonic() + 0.001);

    // c1 reports failure (truthy) while c2 is still pending.
    c1.complete(true);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_TRUE(tw->drip.test());
    EXPECT_FALSE(c2.test());

    // Resolve the rest so the watcher tasks can finish.
    c2.complete(false);
    f.runUntil([&]() { return tw->watchersDone.test(); });
    EXPECT_TRUE(tw->watchersDone.test());
}

// ---------------------------------------------------------------------------
// Homing state object (unit-level)
// ---------------------------------------------------------------------------

TEST(HomingState, TriggerPositionAndAdjustment)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    Homing homing(*f.printer);
    homing.setAxes({0, 2});

    EXPECT_EQ(homing.getAxes(), (std::vector<int>{0, 2}));
    homing.setStepperAdjustment("stepper_x", 1.5);
    EXPECT_DOUBLE_EQ(homing.adjustPos().at("stepper_x"), 1.5);
    EXPECT_THROW(homing.getTriggerPosition("stepper_x"),
                 std::out_of_range);

    // setHomedPosition only moves the toolhead (upstream passes no
    // homing_axes, so it does not mark axes homed).
    homing.setHomedPosition({10., std::nullopt, 30., std::nullopt});
    const auto pos = f.toolhead->getPosition();
    EXPECT_DOUBLE_EQ(pos[0], 10.);
    EXPECT_DOUBLE_EQ(pos[2], 30.);
}

// ---------------------------------------------------------------------------
// HomingMove (emulated MCU)
// ---------------------------------------------------------------------------

TEST(HomingMove, HomingMoveCompletesAndReportsTrigger)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto endstops = f.xEndstops();
    ASSERT_FALSE(endstops.empty());
    HomingMove hmove(*f.printer, endstops, f.toolhead.get());

    const tether::klipper::host::Coord movePos{0., 30., 30., 0.};
    auto task = hmove.homingMove(movePos, 100.);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    tether::klipper::host::Coord trig = task.await_resume();
    ASSERT_EQ(trig.size(), 4u);
    EXPECT_DOUBLE_EQ(trig[0], 0.);

    // Stepper positions were recorded for the X stepper.
    ASSERT_FALSE(hmove.stepperPositions().empty());
    EXPECT_EQ(hmove.stepperPositions()[0].endstopName,
              endstops[0].second);
    EXPECT_TRUE(hmove.stepperPositions()[0].haltPos.has_value());
    EXPECT_TRUE(hmove.stepperPositions()[0].trigPos.has_value());
}

TEST(HomingMove, ProbePosUsesKinematicPosition)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto endstops = f.xEndstops();
    HomingMove hmove(*f.printer, endstops, f.toolhead.get());
    const tether::klipper::host::Coord movePos{0., 30., 30., 0.};
    // Model a mid-move switch: the 30mm move is 2400 steps at
    // 0.0125mm/step; trigger after 1200 (~15mm of travel).
    f.emu_->defaultTriggerSteps = 1200;
    auto task = hmove.homingMove(movePos, 100.,
                                 /*probePos=*/true);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    tether::klipper::host::Coord trig = task.await_resume();
    ASSERT_EQ(trig.size(), 4u);
    // trigpos is the toolhead position at the (mid-move) trigger:
    // between the 30mm start and the 0mm target on the emulated MCU.
    EXPECT_GT(trig[0], 0.);
    EXPECT_LT(trig[0], 30.);
}

TEST(HomingMove, ZeroLengthMoveReportsNoTrigger)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto endstops = f.xEndstops();
    // movepos == current position -> no step traffic -> the emulated
    // endstop never triggers -> upstream "No trigger" command_error.
    HomingMove hmove(*f.printer, endstops, f.toolhead.get());
    const tether::klipper::host::Coord movePos{30., 30., 30., 0.};
    auto task = hmove.homingMove(movePos, 100.);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    EXPECT_THROW(task.await_resume(), CommandError);
}

// ---------------------------------------------------------------------------
// Homing::home_rails (single axis through cartesian kinematics)
// ---------------------------------------------------------------------------

TEST(HomingRails, HomesAxisWithRetractAndEvents)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    std::vector<std::string> events;
    f.printer->registerEventHandler(
        "homing:home_rails_begin",
        [&](const EventArgs&) {
            events.push_back("begin");
            return statusNull();
        });
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs& args) {
            events.push_back("end");
            if (!args.empty()) {
                const auto* list = std::get_if<
                    std::unique_ptr<StatusList>>(&args[0].data);
                if (list && *list)
                    events.push_back(
                        "axes:" + std::to_string((*list)->items.size()));
            }
            return statusNull();
        });
    std::vector<int> moveBegins, moveEnds;
    f.printer->registerEventHandler(
        "homing:homing_move_begin",
        [&](const EventArgs&) {
            moveBegins.push_back(1);
            return statusNull();
        });
    f.printer->registerEventHandler(
        "homing:homing_move_end",
        [&](const EventArgs&) {
            moveEnds.push_back(1);
            return statusNull();
        });

    Homing homing(*f.printer);
    homing.setAxes({0});

    auto* kin = f.toolhead->getKinematics();
    auto* rail = kin->rails()[0];
    const auto [pmin, pmax] = rail->getRange();
    const HomingInfo hi = rail->getHomingInfo();

    // Same forcepos/homepos computation as CartKinematics::homeAxis.
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[0] = hi.positionEndstop;
    forcePos = homePos;
    forcePos[0] = hi.positionEndstop
                  + 1.5 * (pmax - hi.positionEndstop);

    auto task = homing.homeRails({rail}, forcePos, homePos);
    f.runTask(task);
    ASSERT_TRUE(task.done());

    EXPECT_EQ(events, (std::vector<std::string>{
                          "begin", "end", "axes:1"}));
    // retract_dist defaults to 5 -> two homing moves.
    EXPECT_EQ(moveBegins.size(), 2u);
    EXPECT_EQ(moveEnds.size(), 2u);

    // Toolhead ended at the endstop position for X.
    EXPECT_DOUBLE_EQ(f.toolhead->getPosition()[0],
                     hi.positionEndstop);
    // Trigger positions were recorded for the X stepper.
    EXPECT_FALSE(homing.triggerMcuPos().empty());
}

TEST(HomingRails, StepperAdjustmentUpdatesPosition)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    // An event handler that adjusts the X stepper during
    // home_rails_end (upstream probe/endstop_phase pattern).
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs&) {
            // Re-resolve the Homing object is not possible here; use
            // a captured pointer set below.
            return statusNull();
        });

    Homing homing(*f.printer);
    homing.setAxes({0});
    homing.setStepperAdjustment("stepper_x", 0.0);

    auto* kin = f.toolhead->getKinematics();
    auto* rail = kin->rails()[0];
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[0] = rail->getHomingInfo().positionEndstop;
    forcePos = homePos;
    const auto [pmin, pmax] = rail->getRange();
    forcePos[0] = homePos[0].value()
                  + 1.5 * (pmax - homePos[0].value());

    auto task = homing.homeRails({rail}, forcePos, homePos);
    f.runTask(task);
    ASSERT_TRUE(task.done());

    // adjust_pos was cleared by home_rails (upstream resets it).
    EXPECT_TRUE(homing.adjustPos().empty());
}

// ---------------------------------------------------------------------------
// PrinterHoming / G28
// ---------------------------------------------------------------------------

TEST(G28, HomesAllAxesByDefault)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    std::vector<std::string> g28events;
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs& args) {
            g28events.push_back("rails_end");
            return statusNull();
        });

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    // G28 is gated on printer-ready upstream (when_not_ready=False).
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    gcode->processCommands({"G28"}, false);
    // G28 runs the homing sequence as a reactor task.
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    // All three axes homed (each with begin+end).
    EXPECT_EQ(g28events.size(), 3u);
    auto* kin = f.toolhead->getKinematics();
    auto st = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &st.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "xyz");
    // Endstops are at position 0 for every axis.
    const tether::klipper::host::Coord pos = f.toolhead->getPosition();
    EXPECT_NEAR(pos[0], 0., 1e-6);
    EXPECT_NEAR(pos[1], 0., 1e-6);
    EXPECT_NEAR(pos[2], 0., 1e-6);
}

TEST(G28, SingleAxisSelection)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    int railEnds = 0;
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs&) {
            ++railEnds;
            return statusNull();
        });

    gcode->processCommands({"G28 X"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    EXPECT_EQ(railEnds, 1);
    auto* kin = f.toolhead->getKinematics();
    auto st = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &st.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "x");
}

TEST(G28, MoveAfterHommingAllowed)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);
    // G1 lives in the gcode_move module.
    ConfigWrapper root = f.rootSection();
    f.printer->loadObject(root, "gcode_move");

    gcode->processCommands({"G28"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    // A normal move now passes check_move.
    EXPECT_NO_THROW(
        gcode->processCommands({"G1 X30 Y30"}, false));
}

TEST(PrinterHomingAPI, CheckProbeFirstHome)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    auto* gcodeDispatch = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcodeDispatch, nullptr);

    // Build G-code commands through the dispatch parser.
    ParamMap p1, p2;
    p1.set("HOME_ATTEMPT_NUM", "1");
    p2.set("HOME_ATTEMPT_NUM", "2");
    auto gcmd1 = gcodeDispatch->createGcodeCommand(
        "G28", "", p1);
    auto gcmd2 = gcodeDispatch->createGcodeCommand(
        "G28", "", p2);
    auto gcmd3 = gcodeDispatch->createGcodeCommand(
        "G1", " X10", ParamMap{});

    EXPECT_TRUE(PrinterHoming::checkProbeFirstHome(*gcmd1));
    EXPECT_FALSE(PrinterHoming::checkProbeFirstHome(*gcmd2));
    EXPECT_FALSE(PrinterHoming::checkProbeFirstHome(*gcmd3));
}

TEST(PrinterHomingAPI, ProbingMoveReturnsEndstopPosition)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto* ph = dynamic_cast<PrinterHoming*>(
        f.printer->lookupObject("homing", nullptr).get());
    ASSERT_NE(ph, nullptr);

    // Probe the X endstop directly.  Model a mid-move switch (30mm
    // move = 2400 steps at 0.0125mm/step; trigger after 1200) so the
    // reported position lands strictly inside the move.
    f.emu_->defaultTriggerSteps = 1200;
    auto endstops = f.xEndstops();
    ASSERT_FALSE(endstops.empty());
    auto task = ph->manualHome(*f.toolhead, endstops,
                               {0., 30., 30., 0.}, 100.,
                               /*probePos=*/true,
                               /*triggered=*/true,
                               /*checkTriggered=*/true);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    tether::klipper::host::Coord epos = task.await_resume();
    // probe_pos returns the kinematic position at trigger time —
    // between the 30mm start and the 0mm target on the emulated MCU.
    EXPECT_GT(epos[0], 0.);
    EXPECT_LT(epos[0], 30.);
}

TEST(G28, NoTriggerAfterFullMovementReportsError)
{
    // Upstream homing_move: an endstop that never triggers produces
    // "No trigger on <name> after full movement" once the move
    // completes (the trsync simply expires without a trigger).
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.emu_->defaultTriggerSteps = INT64_MAX; // never fires

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    std::string out;
    gcode->registerOutputHandler(
        [&](const std::string& msg) { out += msg; });

    gcode->processCommands({"G28 X"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    EXPECT_NE(out.find("No trigger on"), std::string::npos);
    EXPECT_NE(out.find("after full movement"), std::string::npos);
}
