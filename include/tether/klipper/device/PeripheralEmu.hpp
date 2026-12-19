// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file PeripheralEmu.hpp
 * @brief Firmware-side GPIO peripheral emulation for KlipperDevice.
 *
 * @details
 * Device-side behavioral model for the upstream MCU firmware's GPIO
 * peripheral command set (pinned reference: klipper-upstream @ ce7002b,
 * src/{endstop,adccmds,pwmcmds,gpiocmds}.c).  Layered on
 * device::KlipperDevice::onCommand exactly like TrsyncEmu, so any binary
 * serving a tether_klipper dictionary can answer the peripheral probes the
 * hardware-validation campaign sends (tests/klipper/hardware scenario
 * groups 2/3/6) without real GPIO.
 *
 * Covered commands (formats match upstream DECL_COMMAND strings; the host
 * looks commands up by exact format string):
 *
 *   Endstop (src/endstop.c):
 *     config_endstop oid=%c pin=%c pull_up=%c
 *     endstop_query_state oid=%c
 *         -> endstop_state oid=%c homing=%c next_clock=%u pin_value=%c
 *
 *   Analog in (src/adccmds.c):
 *     config_analog_in oid=%c pin=%u
 *     query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c
 *         rest_ticks=%u bytes_per_report=%c min_value=%hu max_value=%hu
 *         range_check_count=%c
 *         -> analog_in_state oid=%c next_clock=%u values=%*s
 *
 *   PWM out (src/pwmcmds.c):
 *     config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu
 *         default_value=%hu max_duration=%u
 *     queue_pwm_out oid=%c clock=%u value=%hu
 *     update_pwm_out oid=%c value=%hu   (Tether extension - not upstream;
 *         applies the duty immediately at the current clock)
 *
 *   Digital out / soft PWM (src/gpiocmds.c):
 *     config_digital_out oid=%c pin=%u value=%c default_value=%c
 *         max_duration=%u
 *     set_digital_out_pwm_cycle oid=%c cycle_ticks=%u
 *     queue_digital_out oid=%c clock=%u on_ticks=%u
 *     update_digital_out oid=%c value=%c
 *
 *   Fan (Tether extension; upstream fans are plain pwm/digital_out pins):
 *     config_fan oid=%c pin=%u
 *     set_fan_speed oid=%c speed=%hu
 *
 * NOT covered here (owned by other emulations):
 *   - endstop_home / trsync_* / stepper motion -> TrsyncEmu
 *   - config_stepper / queue_step -> KlipperDevice::enableStepperMotion
 *   - spi/i2c/tmcuart/neopixel/sensor queries -> future work
 *
 * Ordering contract: PeripheralEmu registers a simple endstop_query_state
 * handler (homing=0, next_clock=0, live pin level).  When TrsyncEmu is also
 * attached it MUST be constructed AFTER PeripheralEmu so its motion-aware
 * endstop/trsync handlers win the CommandTable overwrite (registerCommand
 * is last-write-wins).  SimulatedMcu does exactly this.
 *
 * Pumping contract: the consumer must call dev.pump() AND emu.tick(dev)
 * each iteration and advance the device clock (advanceClock) in step with
 * real time — same contract as TrsyncEmu.
 *
 * All state is deterministic and simulated: no real GPIO.  Tests and
 * scenario rigs inject pin levels / ADC values through the setters below.
 */
#pragma once

#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

namespace tether::klipper::device {

/// Firmware-side GPIO peripheral emulation (see file doc).
struct PeripheralEmu {
    /// One scheduled PWM duty update (src/pwmcmds.c struct pwm_move).
    struct PwmMove {
        uint64_t clock = 0;   ///< MCU clock (ticks64 domain) to apply at
        uint32_t value = 0;   ///< raw duty count, 0..PWM_MAX
    };

    /// One scheduled digital-out move (src/gpiocmds.c struct digital_move).
    struct DigMove {
        uint64_t clock = 0;
        uint32_t onTicks = 0; ///< on-time within cycleTicks (soft PWM)
    };

    /// Per-OID endstop state (src/endstop.c struct endstop, pin side only).
    struct EndstopSim {
        bool configured = false;
        uint32_t pin = 0;
        bool pullUp = false;
        bool level = false;   ///< simulated gpio_in_read() result
    };

    /// Per-OID analog input state (src/adccmds.c struct analog_in).
    struct AnalogSim {
        bool configured = false;
        uint32_t pin = 0;
        uint16_t value = 0;   ///< simulated gpio_adc_read() result
    };

    /// Active query_analog_in sampling session.
    struct AnalogSampler {
        bool active = false;
        uint64_t nextBegin = 0;   ///< a->next_begin_time (round start)
        uint64_t wake = 0;        ///< timer.waketime (next sample event)
        uint64_t sampleTicks = 0;
        uint64_t restTicks = 0;
        uint32_t sampleCount = 0;
        uint32_t bytesPerReport = 0;
        uint16_t minValue = 0;
        uint16_t maxValue = 0;
        uint32_t rangeCheckCount = 0;
        uint32_t state = 0;       ///< accumulation index (upstream a->state)
        uint16_t acc = 0;         ///< accumulated sum (upstream a->value, u16 wrap)
        uint8_t invalidCount = 0;
        std::vector<uint8_t> data;///< pending report bytes (upstream a->data)
    };

    /// Per-OID hardware-PWM state (src/pwmcmds.c struct pwm_out_s).
    struct PwmSim {
        bool configured = false;
        uint32_t pin = 0;
        uint32_t cycleTicks = 0;
        uint32_t value = 0;        ///< current duty (raw counts)
        uint32_t defaultValue = 0; ///< written on shutdown (DECL_SHUTDOWN)
        uint32_t maxDuration = 0;  ///< safety timeout, 0 = disabled
        uint64_t deadline = 0;     ///< armed end_event deadline (ticks64)
        std::deque<PwmMove> queue; ///< sorted by clock
    };

    /// Per-OID digital-out / soft-PWM state (src/gpiocmds.c
    /// struct digital_out_s + digital_move queue).
    struct DigSim {
        bool configured = false;
        uint32_t pin = 0;
        uint32_t value = 0;         ///< current pin level (0/1)
        uint32_t defaultValue = 0;  ///< shutdown level (DF_DEFAULT_ON)
        uint32_t maxDuration = 0;
        uint32_t cycleTicks = 0;    ///< soft-PWM cycle (set_digital_out_pwm_cycle)
        std::deque<DigMove> queue;  ///< sorted by clock
        // Runtime state of the loaded move (upstream timer + flags).
        bool loaded = false;        ///< a move is currently applied
        bool toggling = false;      ///< DF_TOGGLING: pin alternates
        bool pinOn = false;         ///< current phase level while toggling
        uint32_t onDur = 0;
        uint32_t offDur = 0;
        uint64_t nextEdge = 0;      ///< next toggle edge clock
        uint64_t endTime = 0;       ///< next load time / safety deadline
        bool checkEnd = false;      ///< DF_CHECK_END armed
    };

    /// Per-OID fan state (Tether extension commands).
    struct FanSim {
        bool configured = false;
        uint32_t pin = 0;
        uint32_t speed = 0;         ///< last set_fan_speed value
    };

    explicit PeripheralEmu(device::KlipperDevice& dev) {
        dev.onCommand(
            "config_endstop oid=%c pin=%c pull_up=%c",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 3) return;
                EndstopSim& e = endstops_[static_cast<int>(p[0].integer)];
                e.configured = true;
                e.pin = static_cast<uint32_t>(p[1].integer);
                e.pullUp = p[2].integer != 0;
                // A pulled-up input idles high until a switch pulls it
                // low; unpulled inputs idle low.  Deterministic default.
                e.level = e.pullUp;
            });
        dev.onCommand("endstop_query_state oid=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.empty()) return;
                const int oid = static_cast<int>(p[0].integer);
                auto it = endstops_.find(oid);
                // homing/next_clock belong to the motion-aware model
                // (TrsyncEmu); this fallback reports the live pin only.
                const int pin = (it != endstops_.end() && it->second.level)
                                    ? 1 : 0;
                dev.sendResponse(
                    "endstop_state oid=%c homing=%c next_clock=%u"
                    " pin_value=%c",
                    {p[0], ip(0), ip(0), ip(pin)});
            });

        dev.onCommand("config_analog_in oid=%c pin=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 2) return;
                AnalogSim& a = analogs_[static_cast<int>(p[0].integer)];
                a.configured = true;
                a.pin = static_cast<uint32_t>(p[1].integer);
            });
        dev.onCommand(
            "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
            " rest_ticks=%u bytes_per_report=%c min_value=%hu max_value=%hu"
            " range_check_count=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_query_analog_in (src/adccmds.c): rearm
                // the sampling session; sample_count==0 disables it.
                if (p.size() < 9) return;
                const int oid = static_cast<int>(p[0].integer);
                AnalogSampler& s = samplers_[oid];
                s.active = true;
                s.nextBegin = dev.clock().toTicks64(
                    static_cast<uint32_t>(p[1].integer));
                s.wake = s.nextBegin;
                s.sampleTicks = static_cast<uint32_t>(p[2].integer);
                s.sampleCount = static_cast<uint32_t>(p[3].integer);
                s.restTicks = static_cast<uint32_t>(p[4].integer);
                s.bytesPerReport = static_cast<uint32_t>(p[5].integer);
                s.minValue = protocol::clampCast<uint16_t>(p[6].integer);
                s.maxValue = protocol::clampCast<uint16_t>(p[7].integer);
                s.rangeCheckCount = static_cast<uint32_t>(p[8].integer);
                s.state = 0;
                s.acc = 0;
                s.invalidCount = 0;
                s.data.clear();
                if (s.sampleCount == 0) {
                    // Upstream returns without scheduling the timer.
                    s.active = false;
                    s.state = 1;
                }
                // Upstream: data[48] fixed buffer; larger reports are a
                // config error -> shutdown (adccmds.c).
                if (s.bytesPerReport > 48)
                    dev.requestShutdown();
            });

        dev.onCommand(
            "config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu"
            " default_value=%hu max_duration=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_config_pwm_out (src/pwmcmds.c).
                if (p.size() < 6) return;
                PwmSim& w = pwms_[static_cast<int>(p[0].integer)];
                w.configured = true;
                w.pin = static_cast<uint32_t>(p[1].integer);
                w.cycleTicks = static_cast<uint32_t>(p[2].integer);
                w.value = protocol::clampCast<uint16_t>(p[3].integer);
                w.defaultValue =
                    protocol::clampCast<uint16_t>(p[4].integer);
                w.maxDuration = static_cast<uint32_t>(p[5].integer);
                w.deadline = 0;
                w.queue.clear();
            });
        dev.onCommand("queue_pwm_out oid=%c clock=%u value=%hu",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_queue_pwm_out (src/pwmcmds.c): the move
                // queue is kept sorted by waketime.
                if (p.size() < 3) return;
                PwmSim* w = findPwm(p[0].integer);
                if (!w) return;
                PwmMove m;
                m.clock = dev.clock().toTicks64(
                    static_cast<uint32_t>(p[1].integer));
                m.value = protocol::clampCast<uint16_t>(p[2].integer);
                // If the safety end_event is armed and this update lands
                // beyond it, upstream shuts down immediately
                // (pwmcmds.c: "Scheduled pwm event will exceed
                // max_duration" path via pwm_end_event).
                if (w->deadline && m.clock > w->deadline)
                    dev.requestShutdown();
                auto it = w->queue.begin();
                while (it != w->queue.end() && it->clock <= m.clock)
                    ++it;
                w->queue.insert(it, m);
            });
        // Tether extension (not upstream): immediate duty update, used by
        // the io-validation campaign ramp.  Routed through the same queue
        // machinery at the current clock.
        dev.onCommand("update_pwm_out oid=%c value=%hu",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 2) return;
                PwmSim* w = findPwm(p[0].integer);
                if (!w) return;
                PwmMove m;
                m.clock = dev.clock().ticks64();
                m.value = protocol::clampCast<uint16_t>(p[1].integer);
                auto it = w->queue.begin();
                while (it != w->queue.end() && it->clock <= m.clock)
                    ++it;
                w->queue.insert(it, m);
            });

        dev.onCommand(
            "config_digital_out oid=%c pin=%u value=%c default_value=%c"
            " max_duration=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_config_digital_out (src/gpiocmds.c).
                if (p.size() < 5) return;
                DigSim& d = digOuts_[static_cast<int>(p[0].integer)];
                d.configured = true;
                d.pin = static_cast<uint32_t>(p[1].integer);
                d.value = p[2].integer != 0 ? 1u : 0u;
                d.defaultValue = p[3].integer != 0 ? 1u : 0u;
                d.maxDuration = static_cast<uint32_t>(p[4].integer);
                d.cycleTicks = 0;
                d.queue.clear();
                d.loaded = false;
                d.toggling = false;
                d.checkEnd = false;
                d.endTime = 0;
            });
        dev.onCommand("set_digital_out_pwm_cycle oid=%c cycle_ticks=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_set_digital_out_pwm_cycle (src/gpiocmds.c).
                if (p.size() < 2) return;
                auto it = digOuts_.find(static_cast<int>(p[0].integer));
                if (it == digOuts_.end()) return;
                it->second.cycleTicks =
                    static_cast<uint32_t>(p[1].integer);
            });
        dev.onCommand("queue_digital_out oid=%c clock=%u on_ticks=%u",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_queue_digital_out (src/gpiocmds.c).
                if (p.size() < 3) return;
                DigSim* d = findDigOut(p[0].integer);
                if (!d) return;
                DigMove m;
                m.clock = dev.clock().toTicks64(
                    static_cast<uint32_t>(p[1].integer));
                m.onTicks = static_cast<uint32_t>(p[2].integer);
                // Upstream: a move scheduled beyond the armed end_time
                // while DF_CHECK_END is set shuts down immediately.
                if (d->checkEnd && m.clock > d->endTime)
                    dev.requestShutdown();
                auto it = d->queue.begin();
                while (it != d->queue.end() && it->clock <= m.clock)
                    ++it;
                d->queue.insert(it, m);
            });
        dev.onCommand("update_digital_out oid=%c value=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                // Mirrors command_update_digital_out (src/gpiocmds.c):
                // invalid while a move queue is active (upstream shuts
                // down), otherwise applies immediately and rearms the
                // max_duration safety check for non-default values.
                if (p.size() < 2) return;
                DigSim* d = findDigOut(p[0].integer);
                if (!d) return;
                if (!d->queue.empty()) {
                    dev.requestShutdown();
                    return;
                }
                const uint64_t now = dev.clock().ticks64();
                d->loaded = true;
                d->toggling = false;
                d->value = p[1].integer != 0 ? 1u : 0u;
                d->queue.clear();
                if (d->value != d->defaultValue && d->maxDuration) {
                    d->checkEnd = true;
                    d->endTime = now + d->maxDuration;
                } else {
                    d->checkEnd = false;
                    d->endTime = 0;
                }
            });

        dev.onCommand("config_fan oid=%c pin=%u",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 2) return;
                FanSim& f = fans_[static_cast<int>(p[0].integer)];
                f.configured = true;
                f.pin = static_cast<uint32_t>(p[1].integer);
            });
        dev.onCommand("set_fan_speed oid=%c speed=%hu",
            [this](const std::vector<protocol::ParamValue>& p) {
                if (p.size() < 2) return;
                FanSim& f = fans_[static_cast<int>(p[0].integer)];
                f.speed = protocol::clampCast<uint16_t>(p[1].integer);
            });
    }

    /// Advance all peripheral state machines to the device clock.
    /// Call once per device pump (same contract as TrsyncEmu::tick).
    void tick(device::KlipperDevice& dev)
    {
        const uint64_t now = dev.clock().ticks64();

        // ADC sampling sessions (src/adccmds.c analog_in_event +
        // analog_in_task fused: the report flush runs inline at sample
        // completion, equivalent to the upstream task running in the same
        // main-loop iteration).
        for (auto& [oid, s] : samplers_) {
            if (!s.active) continue;
            // Guard against pathological configs spinning forever.  With
            // sample_ticks==0 upstream would re-fire the timer every
            // main-loop pass, so one event per tick() is the faithful
            // rate; otherwise drain every due event (a starved pump can
            // leave many behind).
            const int maxEvents = s.sampleTicks == 0 ? 1 : 4096;
            for (int guard = 0; s.active && s.wake <= now &&
                 guard < maxEvents; ++guard) {
                analogEvent(dev, oid, s);
            }
            if (s.active && s.sampleTicks == 0 && s.wake <= now)
                s.wake = now; // degenerate config: one event per tick
        }

        // Hardware PWM queues (src/pwmcmds.c pwm_event/pwm_end_event).
        for (auto& [oid, w] : pwms_) {
            if (!w.configured) continue;
            while (!w.queue.empty() && w.queue.front().clock <= now) {
                const PwmMove m = w.queue.front();
                w.queue.pop_front();
                w.value = m.value;
                // Upstream checks the NEXT queued event against
                // max_duration when the current one is applied.
                if (!w.queue.empty() && w.maxDuration &&
                    m.value != w.defaultValue &&
                    w.queue.front().clock > m.clock + w.maxDuration) {
                    dev.requestShutdown();
                }
                // Arm/disarm the pwm_end_event safety deadline.
                w.deadline = (w.queue.empty() && w.maxDuration &&
                              m.value != w.defaultValue)
                                 ? m.clock + w.maxDuration
                                 : 0;
            }
            if (w.deadline && now >= w.deadline) {
                // pwm_end_event: "Missed scheduling of next hard pwm
                // event" -> shutdown.
                dev.requestShutdown();
                w.deadline = 0;
            }
        }

        // Digital outs / soft PWM (src/gpiocmds.c digital_load_event +
        // digital_toggle_event).
        for (auto& [oid, d] : digOuts_) {
            if (!d.configured) continue;
            while (!d.queue.empty() && d.queue.front().clock <= now)
                loadDigMove(dev, d);
            if (d.toggling) {
                int guard = 0;
                while (d.nextEdge <= now && guard++ < 4096) {
                    d.pinOn = !d.pinOn;
                    d.value = d.pinOn ? 1u : 0u;
                    const uint64_t dur =
                        d.pinOn ? d.onDur : d.offDur;
                    if (dur == 0) break; // degenerate; avoid spin
                    d.nextEdge += dur;
                }
            }
            if (d.checkEnd && now >= d.endTime) {
                if (d.queue.empty()) {
                    // digital_load_event with an empty move queue:
                    // upstream shutdown("Missed scheduling of next
                    // digital out event").
                    dev.requestShutdown();
                    d.checkEnd = false;
                }
                // Queue non-empty: the due move was already loaded
                // above and recomputed endTime.
            }
        }

        // DECL_SHUTDOWN handlers (pwm_shutdown / digital_out_shutdown):
        // on shutdown every output returns to its default value.
        if (dev.isShutdown() && !shutdownApplied_) {
            shutdownApplied_ = true;
            for (auto& [oid, w] : pwms_)
                if (w.configured) {
                    w.value = w.defaultValue;
                    w.queue.clear();
                    w.deadline = 0;
                }
            for (auto& [oid, d] : digOuts_)
                if (d.configured) {
                    d.value = d.defaultValue;
                    d.toggling = false;
                    d.loaded = false;
                    d.queue.clear();
                    d.checkEnd = false;
                }
        }
    }

    // ---- simulated inputs -------------------------------------------------

    /// Set the simulated endstop pin level (gpio_in_read result).
    void setEndstopLevel(uint8_t oid, bool level) {
        auto it = endstops_.find(static_cast<int>(oid));
        if (it != endstops_.end()) it->second.level = level;
    }
    /// Current simulated endstop pin level (false if unconfigured).
    bool endstopLevel(uint8_t oid) const {
        auto it = endstops_.find(static_cast<int>(oid));
        return it != endstops_.end() && it->second.level;
    }

    /// Set the simulated ADC source value for an analog_in OID
    /// (gpio_adc_read result, 0..ADC_MAX range is the caller's concern).
    void setAnalogValue(uint8_t oid, uint16_t value) {
        analogs_[static_cast<int>(oid)].value = value;
    }
    uint16_t analogValue(uint8_t oid) const {
        auto it = analogs_.find(static_cast<int>(oid));
        return it != analogs_.end() ? it->second.value : 0;
    }

    /// Last analog_in_state report payload (raw LE uint16 samples) for
    /// an OID, or empty if none sent yet.
    const std::vector<uint8_t>& analogLastReport(uint8_t oid) const {
        static const std::vector<uint8_t> empty;
        auto it = lastAnalogReport_.find(static_cast<int>(oid));
        return it != lastAnalogReport_.end() ? it->second : empty;
    }
    /// Total analog_in_state reports emitted.
    size_t analogReportCount() const { return analogReportCount_; }

    // ---- inspection --------------------------------------------------------

    bool endstopConfigured(uint8_t oid) const {
        auto it = endstops_.find(static_cast<int>(oid));
        return it != endstops_.end() && it->second.configured;
    }
    bool analogConfigured(uint8_t oid) const {
        auto it = analogs_.find(static_cast<int>(oid));
        return it != analogs_.end() && it->second.configured;
    }
    /// Current raw PWM duty (0..cycleTicks-domain count as last set).
    bool pwmValue(uint8_t oid, uint32_t& out) const {
        auto it = pwms_.find(static_cast<int>(oid));
        if (it == pwms_.end() || !it->second.configured) return false;
        out = it->second.value;
        return true;
    }
    /// Current digital-out pin level.
    bool digitalValue(uint8_t oid, uint32_t& out) const {
        auto it = digOuts_.find(static_cast<int>(oid));
        if (it == digOuts_.end() || !it->second.configured) return false;
        out = it->second.value;
        return true;
    }
    bool fanSpeed(uint8_t oid, uint32_t& out) const {
        auto it = fans_.find(static_cast<int>(oid));
        if (it == fans_.end() || !it->second.configured) return false;
        out = it->second.speed;
        return true;
    }

private:
    static protocol::ParamValue ip(int32_t v) {
        protocol::ParamValue p;
        p.integer = v;
        p.isInteger = true;
        return p;
    }

    PwmSim* findPwm(int32_t oid) {
        auto it = pwms_.find(static_cast<int>(oid));
        return it == pwms_.end() ? nullptr : &it->second;
    }
    DigSim* findDigOut(int32_t oid) {
        auto it = digOuts_.find(static_cast<int>(oid));
        return it == digOuts_.end() ? nullptr : &it->second;
    }

    /// One analog_in_event step (src/adccmds.c): accumulate
    /// sample_count reads, then complete a round.
    void analogEvent(device::KlipperDevice& dev, int oid,
                     AnalogSampler& s)
    {
        const uint16_t value = analogValue(
            static_cast<uint8_t>(oid));
        // Upstream: state >= sample_count starts a fresh accumulation;
        // otherwise the new read is added to the running sum.  state ==
        // sample_count means "round complete, awaiting task emit" — the
        // emit already ran inline, so it is consumed (sampleCount+1).
        if (s.state >= s.sampleCount) {
            s.state = 0;
            s.acc = value;
        } else {
            s.acc = static_cast<uint16_t>(s.acc + value);
        }
        ++s.state;
        s.wake += s.sampleTicks;
        if (s.state < s.sampleCount)
            return; // more samples this round

        // Round complete: range check (try_shutdown on persistent
        // out-of-range, src/adccmds.c -> sched_try_shutdown).
        if (s.acc >= s.minValue && s.acc <= s.maxValue) {
            s.invalidCount = 0;
        } else {
            ++s.invalidCount;
            // Upstream compares unconditionally: range_check_count==0
            // shuts down on the first out-of-range sample.
            if (s.invalidCount >= s.rangeCheckCount) {
                dev.requestShutdown();
                s.invalidCount = 0;
            }
        }
        // Next round begins rest_ticks after this round's begin
        // (a->next_begin_time += a->rest_time).  Upstream performs this
        // update in analog_in_event BEFORE analog_in_task emits the
        // report, so next_clock carries the NEXT round's begin time.
        s.nextBegin += s.restTicks;
        s.wake = s.nextBegin;
        // Mark consumed so the next event starts a fresh accumulation
        // (upstream reaches this via analog_in_task's state++).
        s.state = s.sampleCount + 1;
        // Emit the accumulated sample into the report buffer
        // (analog_in_task): two LE bytes per sample; flush when the next
        // sample would exceed bytes_per_report.
        s.data.push_back(static_cast<uint8_t>(s.acc & 0xFF));
        s.data.push_back(static_cast<uint8_t>((s.acc >> 8) & 0xFF));
        if (s.data.size() + 2 > s.bytesPerReport) {
            protocol::ParamValue vals;
            vals.isInteger = false;
            vals.bytes = s.data;
            dev.sendResponse(
                "analog_in_state oid=%c next_clock=%u values=%*s",
                {ip(oid), ip(static_cast<int32_t>(s.nextBegin)), vals});
            lastAnalogReport_[oid] = s.data;
            ++analogReportCount_;
            s.data.clear();
        }
    }

    /// Apply the next queued digital move (digital_load_event).
    void loadDigMove(device::KlipperDevice& dev, DigSim& d)
    {
        const DigMove m = d.queue.front();
        d.queue.pop_front();
        const uint64_t c = m.clock;
        d.loaded = true;

        // Classify: static off (on_ticks==0), static on
        // (on_ticks >= cycle_ticks — note cycle_ticks==0 makes every
        // nonzero on_ticks static-on, matching upstream), else toggling.
        const bool staticOff = (m.onTicks == 0);
        const bool staticOn =
            !staticOff && (d.cycleTicks == 0 || m.onTicks >= d.cycleTicks);

        d.checkEnd = false;
        d.endTime = 0;
        if (staticOff || staticOn) {
            d.toggling = false;
            d.value = staticOn ? 1u : 0u;
            // Non-default static levels get the max_duration safety
            // deadline (upstream arms DF_CHECK_END -> load_event ->
            // shutdown on empty queue).
            if (d.value != d.defaultValue && d.maxDuration) {
                d.checkEnd = true;
                d.endTime = c + d.maxDuration;
            }
        } else {
            // Soft PWM: pin starts ON, then toggles on/off each
            // on_duration/off_duration (digital_toggle_event).
            d.toggling = true;
            d.pinOn = true;
            d.value = 1;
            d.onDur = m.onTicks;
            d.offDur = d.cycleTicks - m.onTicks;
            d.nextEdge = c + d.onDur;
            if (d.maxDuration) {
                d.checkEnd = true;
                d.endTime = c + d.maxDuration;
            }
        }
        if (!d.queue.empty()) {
            const uint64_t w = d.queue.front().clock;
            if (d.checkEnd && d.endTime < w) {
                // "Scheduled digital out event will exceed
                // max_duration" (src/gpiocmds.c).
                dev.requestShutdown();
            }
            d.endTime = w;
            d.checkEnd = true;
        }
    }

    std::map<int, EndstopSim> endstops_;
    std::map<int, AnalogSim> analogs_;
    std::map<int, AnalogSampler> samplers_;
    std::map<int, PwmSim> pwms_;
    std::map<int, DigSim> digOuts_;
    std::map<int, FanSim> fans_;
    std::map<int, std::vector<uint8_t>> lastAnalogReport_;
    size_t analogReportCount_ = 0;
    bool shutdownApplied_ = false;
};

} // namespace tether::klipper::device
