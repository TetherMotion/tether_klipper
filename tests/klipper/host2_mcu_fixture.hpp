// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file host2_mcu_fixture.hpp
 * @brief Shared host2 MCU fixture: firmware-side trsync/endstop/stepper
 *        emulation (TrsyncEmu) over a real KlipperDevice loopback pair,
 *        plus the HomingFixture harness (printer + MCU + pump loop).
 *
 *        Extracted from test_klipper_homing.cpp (KLIPPY-035) so probe-move
 *        and state-transition tests for the leveling/homing modules
 *        (KLIPPY-042/043/044) can drive real MCU step traffic.
 */

#pragma once

#include <gtest/gtest.h>

#include <cstdio>
#include <deque>
#include <functional>
#include <initializer_list>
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

protocol::ParamValue bytesParam(const std::string& data)
{
    protocol::ParamValue p;
    p.bytes.assign(data.begin(), data.end());
    p.isInteger = false;
    return p;
}

protocol::ParamValue bytesParam(const std::vector<uint8_t>& data)
{
    protocol::ParamValue p;
    p.bytes = data;
    p.isInteger = false;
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
        int64_t enqPos = 0;      // signed steps ever enqueued; enqPos-pos
                                // is the signed not-yet-executed backlog
    };

    /// Per-endstop sampling state (keyed by endstop oid).
    struct EndstopState {
        bool armed = false;     // ESF_HOMING: sample_count != 0
        bool hit = false;       // latched trigger (persists until re-arm)
        uint64_t armClock = 0;
        uint32_t triggerClock = 0;
        /// trigger_analog homing_clock (upstream ta->homing_clock):
        /// armed clock at trigger_analog_home, overwritten with the
        /// trigger time on fire, and NOT cleared by the disarm frame —
        /// trigger_analog_query_state returns it unconditionally.
        uint32_t taClock = 0;
        int trsyncOid = 0;
        int triggerReason = 0;
        int pinValue = 0;       // pin level that counts as triggered
        int pinLevel = 0;       // current pin read value
        uint32_t restTicks = 0; // resample period (endstop_home arg4)
        std::map<int, int64_t> armPos; // stepper pos at arm time
        std::map<int, int64_t> armEnq; // enqPos at arm time: executed pos
                                     // reaches this exactly when the
                                     // pre-arm backlog drains, i.e. at
                                     // the first post-arm step
        uint64_t motionStart = 0; // first post-arm step execution
        int motionSoid = -1;      // stepper that started the motion
        int64_t motionStartPos = 0; // executed pos at motion start
        int64_t triggerSteps = 0; // >0: fire after N steps of travel
        /// Set when the bound trsync's expire clock has been reached
        /// during this tick: the move is over by definition, so the
        /// "switch sits at the move target" model may fire without
        /// waiting for the quiet period (which a starved pump can
        /// otherwise miss).
        bool atDeadline = false;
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
                    e.armEnq.clear();
                    for (auto& [soid, st] : steppers_) {
                        e.armPos[soid] = executedPos(dev, soid);
                        e.armEnq[soid] = st.enqPos;
                        e.evalPos[soid] = e.armPos[soid];
                    }
                    if (getenv("HOMING_DEBUG") && e.armed) {
                        for (auto& [soid, st] : steppers_)
                            std::fprintf(stderr,
                                         "[emu] endstop_home oid=%d"
                                         " armpos soid=%d pos=%lld"
                                         " enq=%lld pend=%zu hit=%lld\n",
                                         static_cast<int>(p[0].integer),
                                         soid, (long long)st.pos,
                                         (long long)st.enqPos,
                                         st.pending.size(),
                                         (long long)(e.hitPos.count(soid)
                                             ? e.hitPos[soid].pos : -1));
                    }
                }
            });
        // trigger_analog (klippy/extras/probe_eddy_current.py et al.):
        // same trsync homing handshake as endstop_home, but the "pin"
        // is an analog threshold crossing.  The emu models the crossing
        // with the same stepper-travel machinery (defaultTriggerSteps /
        // move-end quiet period); monitor_ticks == 0 disarms (upstream
        // command_trigger_analog_home checks args[5]; the host's
        // clearHome sends an all-zero frame).
        dev.onCommand(
            "trigger_analog_home oid=%c trsync_oid=%c trigger_reason=%c"
            " error_reason=%c clock=%u monitor_ticks=%u monitor_max=%u",
            [this, &dev](
                const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 7)
                    return;
                trigAnalogHomes.push_back(p);
                EndstopState& e =
                    endstops_[static_cast<int>(p[0].integer)];
                e.armed = static_cast<int>(p[5].integer) != 0;
                if (!e.armed) {
                    e.hit = false;
                    return;
                }
                e.hit = false;
                e.taClock = static_cast<uint32_t>(p[4].integer);
                e.armClock = dev.clock().ticks64();
                e.motionStart = 0;
                e.motionSoid = -1;
                e.motionStartPos = 0;
                e.triggerSteps = defaultTriggerSteps;
                e.trsyncOid = static_cast<int>(p[1].integer);
                e.triggerReason = static_cast<int>(p[2].integer);
                e.pinValue = 1;
                e.pinLevel = 0;
                e.restTicks = 0;
                e.armPos.clear();
                e.evalPos.clear();
                e.armEnq.clear();
                for (auto& [soid, st] : steppers_) {
                    e.armPos[soid] = executedPos(dev, soid);
                    e.armEnq[soid] = st.enqPos;
                    e.evalPos[soid] = e.armPos[soid];
                }
            });
        dev.onCommand("trigger_analog_query_state oid=%c",
                      [this, &dev](
                          const std::vector<protocol::ParamValue>& p) {
                          if (p.empty())
                              return;
                          auto it = endstops_.find(
                              static_cast<int>(p[0].integer));
                          const EndstopState* e =
                              it == endstops_.end() ? nullptr
                                                    : &it->second;
                          const int homing =
                              e && e->armed && !e->hit ? 1 : 0;
                          // homing_clock mirrors upstream ta->homing_clock:
                          // the armed clock until the trigger overwrites
                          // it, and it survives the disarm frame.
                          const uint32_t homingClock =
                              e ? e->taClock : 0;
                          dev.sendResponse(
                              "trigger_analog_state oid=%c homing=%c"
                              " homing_clock=%u",
                              {p[0], intParam(homing),
                               intParam(static_cast<int32_t>(
                                   homingClock))});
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
        // Let endstops fire at the trsync deadline: a starved pump can
        // step past the quiet period the move-end model needs, and the
        // expire path would then report "no trigger" for a switch that
        // is simply sitting at the move target.
        for (auto& [eoid, e] : endstops_) {
            e.atDeadline = false;
            if (!e.armed || e.hit)
                continue;
            auto tit = trsyncs_.find(e.trsyncOid);
            if (tit == trsyncs_.end())
                continue;
            e.atDeadline = tit->second.canTrigger &&
                           tit->second.hasExpire &&
                           now >= tit->second.expireClock;
        }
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
                // Motion start: the first post-arm step is the one
                // that executes once the pre-arm backlog drains —
                // i.e. when the executed position crosses armEnq
                // (enqPos sampled at endstop_home).  Using the
                // enqueue boundary rather than "any position change"
                // keeps the baseline immune to prior moves' steps
                // still draining on device-clock time when the arm
                // command arrives (e.g. the probe lift preceding a
                // descend).  pos lands exactly on armEnq because
                // enqPos-pos is the signed live backlog.
                for (int soid : bit->second) {
                    StepperState& st = steppers_[soid];
                    auto pit = e.armEnq.find(soid);
                    if (pit == e.armEnq.end())
                        continue;
                    const int64_t tgt = pit->second;
                    // Strict crossing covers folds that jump past
                    // tgt; the equality clause covers pos landing
                    // exactly on tgt (full pre-arm backlog drained)
                    // — without it a move fully enqueued before the
                    // arm would never register a motion start.
                    const bool crossed =
                        (st.prevPos <= tgt && st.pos > tgt) ||
                        (st.prevPos >= tgt && st.pos < tgt) ||
                        (st.pos == tgt && st.pos != st.prevPos);
                    if (crossed) {
                        e.motionStart = now;
                        e.motionSoid = soid;
                        e.motionStartPos = tgt;
                        e.evalPos[soid] = tgt;
                        break;
                    }
                }
                // A move fully enqueued before the arm lands exactly on
                // armEnq and stops there, so the crossing above fires on
                // one single tick.  If the pump skips that tick (starved
                // reactor) the motion start is never observed and the
                // deadline fallback below would be unreachable.  At the
                // deadline the move is over by definition, so accept a
                // drained stepper's position as the motion start.
                bool startedAtDeadline = false;
                if (e.motionStart == 0 && e.atDeadline) {
                    for (int soid : bit->second) {
                        StepperState& st = steppers_[soid];
                        if (st.active || !st.pending.empty())
                            continue;
                        auto pit = e.armEnq.find(soid);
                        if (pit == e.armEnq.end())
                            continue;
                        e.motionStart = now;
                        e.motionSoid = soid;
                        e.motionStartPos = pit->second;
                        e.evalPos[soid] = pit->second;
                        startedAtDeadline = true;
                        break;
                    }
                }
                if (!startedAtDeadline)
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
                           (e.atDeadline ||
                            now - st.lastActive64 >= kEndstopQuietTicks);
                }
            }
            if (!fire)
                continue;
            if (getenv("HOMING_DEBUG"))
                std::fprintf(stderr,
                             "[emu] endstop %d trigger now=%llu"
                             " arm=%llu motion=%llu lastStep=%u"
                             " pos=%lld mstart=%lld\n",
                             oid, (unsigned long long)now,
                             (unsigned long long)e.armClock,
                             (unsigned long long)e.motionStart,
                             st.lastExec32,
                             (long long)st.pos,
                             (long long)e.motionStartPos);
            e.hit = true;
            e.pinLevel = e.pinValue;
            const int64_t hd = st.pos - e.motionStartPos;
            e.hitPos[e.motionSoid] = EndstopState::HitInfo{
                st.pos, hd > 0 ? 1 : (hd < 0 ? -1 : 1)};
            // Upstream records the trigger at the MCU's current clock
            // when the endstop is processed (timer_read_time), so the
            // host's find_past_position includes the last step.
            e.triggerClock = static_cast<uint32_t>(now & 0xFFFFFFFFull);
            e.taClock = e.triggerClock;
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
        if (st.needReset) {
            if (getenv("HOMING_DEBUG") && p[2].integer > 0)
                std::fprintf(stderr,
                             "[emu] queue_step oid=%d DISCARDED"
                             " count=%u now=%llu\n",
                             oid, (unsigned)p[2].integer,
                             (unsigned long long)dev.clock().ticks64());
            return;
        }
        StepMove m;
        m.interval = static_cast<uint32_t>(p[1].integer);
        m.count = static_cast<uint32_t>(p[2].integer) & 0xFFFFu;
        m.add = static_cast<int32_t>(p[3].integer);
        m.dir = st.pendingDir;
        if (m.count == 0)
            return;
        st.enqPos += static_cast<int64_t>(m.dir) * m.count;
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
                if (onStepMoveStart)
                    onStepMoveStart(oid, st.cur, st.curFirst, now);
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
            // freeze the reported position, set SF_NEED_RESET, and
            // DRAIN the whole move queue — queued moves do not
            // survive a trigger (stepper.c stepper_stop pops every
            // node).  Dropped steps were counted in enqPos at enqueue
            // time but will never run — subtract them so enqPos-pos
            // stays the live backlog.
            if (st.active) {
                st.enqPos -= static_cast<int64_t>(st.cur.dir) *
                             (st.cur.count - st.counted);
            }
            for (const StepMove& m : st.pending)
                st.enqPos -= static_cast<int64_t>(m.dir) * m.count;
            st.pending.clear();
            st.frozenPos = st.pos;
            st.active = false;
            st.counted = 0;
            st.sched32 = 0;
            st.needReset = true;
        }
    }

    std::vector<protocol::ParamValue> lastHome;
    std::vector<std::vector<protocol::ParamValue>> trigAnalogHomes;
    std::map<int, EndstopState> endstops_;
    std::map<int, TrsyncState> trsyncs_;
    std::map<int, StepperState> steppers_;
    std::map<int, std::vector<int>> stopBindings_;
    uint64_t lastQueueStepClock_ = 0;
    /// Fires once per StepMove when it becomes the active move, with
    /// the move's absolute first-step time (ticks64) and the current
    /// device clock.  Tests use this to observe exact scheduled
    /// motion times.
    std::function<void(int, const StepMove&, uint64_t, uint64_t)>
        onStepMoveStart;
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
    explicit HomingFixture(
        const std::string& config = cartesianConfig(),
        std::function<void(ModuleRegistry&)> extraModules = {},
        StartArgs startArgs = {})
    {
        args = startArgs;
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerHomingModule(printer->moduleRegistry());
        if (extraModules)
            extraModules(printer->moduleRegistry());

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

    std::shared_ptr<ToolHead> makeToolHead(
        std::initializer_list<const char*> extraObjects = {})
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
        // Extra objects (probe, bed_mesh, leveling modules, ...) load
        // in caller order — matching upstream config-section order —
        // still before klippy:connect finalizes MCU config.  Suffixed
        // sections ("endstop_phase stepper_x") resolve through the
        // base module name's loadConfigPrefix factory.
        for (const char* name : extraObjects) {
            const std::string sname(name);
            const auto sp = sname.find(' ');
            const std::string base =
                sp == std::string::npos ? sname : sname.substr(0, sp);
            if (printer->moduleRegistry().hasModule(base))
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

/// Firmware-side I2C device: answers i2c_transfer from a small
/// register file keyed on the first write byte.  `status` selects the
/// i2c_bus_status enum wire value (0 = SUCCESS).
struct FakeI2cDevice {
    void attach(device::KlipperDevice& dev)
    {
        dev.onCommand(
            "i2c_transfer oid=%c write=%*s read_len=%u",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 3)
                    return;
                const auto& w = p[1].bytes;
                const uint32_t readLen =
                    static_cast<uint32_t>(p[2].integer);
                writes.push_back(w);
                std::string resp;
                if (w.empty()) {
                    if (!emptyWriteQueue.empty()) {
                        const auto& q = emptyWriteQueue.front();
                        resp.assign(q.begin(), q.end());
                        emptyWriteQueue.pop_front();
                    } else {
                        resp.assign(emptyWriteResp.begin(),
                                    emptyWriteResp.end());
                    }
                } else {
                    auto qit = readQueues.find(w[0]);
                    if (qit != readQueues.end() && !qit->second.empty()) {
                        const auto& q = qit->second.front();
                        resp.assign(q.begin(), q.end());
                        qit->second.pop_front();
                    } else {
                        auto it = regs.find(w[0]);
                        if (it != regs.end())
                            resp.assign(it->second.begin(),
                                        it->second.end());
                    }
                }
                if (resp.size() < readLen)
                    resp.append(readLen - resp.size(), '\0');
                resp.resize(readLen);
                dev.sendResponse(
                    "i2c_response oid=%c i2c_bus_status=%c"
                    " response=%*s",
                    {p[0], intParam(status), bytesParam(resp)});
            });
    }

    std::map<uint8_t, std::vector<uint8_t>> regs;
    /// FIFO of responses per register for reads that must return
    /// different data on consecutive accesses (BMP180 reads temp then
    /// pressure from the same 0xF6 register).
    std::map<uint8_t, std::deque<std::vector<uint8_t>>> readQueues;
    /// Response for reads issued with an empty write field (AHT10).
    std::vector<uint8_t> emptyWriteResp;
    /// FIFO of responses for consecutive empty-write reads (HTU21D
    /// issues a temperature then a humidity read per sample).
    std::deque<std::vector<uint8_t>> emptyWriteQueue;
    std::vector<std::vector<uint8_t>> writes;
    int32_t status = 0; // I2C_BUS_SUCCESS
};

} // namespace
