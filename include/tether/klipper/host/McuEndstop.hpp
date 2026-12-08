#pragma once

/**
 * @file McuEndstop.hpp
 * @brief MCU endstop / trigger-sync host objects (KLIPPY-024), porting
 * klippy/mcu.py MCU_trsync, TriggerDispatch, MCU_endstop and the
 * chelper/trdispatch.c cross-MCU coordination state machine.
 *
 * Upstream trdispatch runs in C under a mutex; this port is
 * single-reactor-threaded so no locking is needed. The wire protocol is
 * identical: trsync_start arms periodic trsync_state reports, the first
 * MCU to report can_trigger=0 propagates trsync_trigger to all MCUs,
 * and lagging MCUs get trsync_set_timeout extensions computed from
 * per-MCU clock estimates.
 */

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tether::klipper::host {

/// Upstream MCU_trsync.REASON_* constants.
enum TrsyncReason : uint8_t {
    kTrsyncEndstopHit = 1,
    kTrsyncHostRequest = 2,
    kTrsyncPastEndTime = 3,
    kTrsyncCommsTimeout = 4,
};

/// Upstream mcu.py module constants.
inline constexpr double kTrsyncTimeout = 0.025;
inline constexpr double kTrsyncSingleMcuTimeout = 0.250;

/**
 * @brief Interface implemented by stepper objects participating in
 * homing trigger synchronization (upstream stepper.get_mcu/get_oid/
 * get_name/note_homing_end).
 */
class TriggerStepper {
public:
    virtual ~TriggerStepper() = default;
    /// Upstream stepper.get_mcu() — the MCU the stepper is attached to.
    virtual Mcu* getMcu() const = 0;
    /// Upstream stepper.get_oid() — the stepper's OID on that MCU.
    virtual int getOid() const = 0;
    /// Upstream stepper.get_name() — e.g. "stepper_x".
    virtual const std::string& getName() const = 0;
    /// Upstream stepper.note_homing_end().
    virtual void noteHomingEnd() = 0;
};

// ---------------------------------------------------------------------------
// trdispatch (chelper/trdispatch.c port)
// ---------------------------------------------------------------------------

class TrDispatchMcu;

/**
 * @brief Upstream 'struct trdispatch': coordinates trsync_state reports
 * across all MCUs of one homing session.
 */
class TrDispatch {
public:
    TrDispatch() = default;

    /// Upstream trdispatch_mcu_alloc + list_add_tail.
    TrDispatchMcu& addMcu(McuSerial& serial, uint32_t cmdQueue, int oid);

    /// Upstream trdispatch_start: arm the session with @p reason.
    void start(uint8_t reason);
    /// Upstream trdispatch_stop.
    void stop();

    bool isActive() const { return isActive_; }
    bool canTrigger() const { return canTrigger_; }
    uint8_t dispatchReason() const { return dispatchReason_; }
    std::vector<std::unique_ptr<TrDispatchMcu>>& mcus() { return mcus_; }
    const std::vector<std::unique_ptr<TrDispatchMcu>>& mcus() const {
        return mcus_;
    }

    /// Upstream handle_trsync_state (fastreader callback).
    void handleState(TrDispatchMcu& tdm, const ResponseParams& params,
                     double eventtime);

private:
    std::vector<std::unique_ptr<TrDispatchMcu>> mcus_;
    bool isActive_ = false;
    bool canTrigger_ = false;
    uint8_t dispatchReason_ = 0;
};

/**
 * @brief Upstream 'struct trdispatch_mcu': per-MCU trsync state used by
 * TrDispatch for timeout extension and trigger propagation.
 */
class TrDispatchMcu {
public:
    TrDispatchMcu(TrDispatch& td, McuSerial& serial, uint32_t cmdQueue,
                  int oid)
        : td_(&td), serial_(&serial), cq_(cmdQueue), oid_(oid) {}

    /// Upstream trdispatch_mcu_setup.
    void setup(int64_t lastStatusClock, int64_t expireClock,
               int64_t expireTicks, int64_t minExtendTicks);

    /// Upstream send_trsync_trigger (reason = td->dispatch_reason).
    void sendTrigger();
    /// Upstream send_trsync_set_timeout (req_clock = expire_clock).
    void sendSetTimeout();

    TrDispatch* td_;
    McuSerial* serial_;
    uint32_t cq_;
    int oid_;

    // Fields guarded by td_'s single-threaded reactor context.
    ClockEstimate ce_;
    int64_t lastStatusClock_ = 0;
    int64_t expireClock_ = 0;
    int64_t expireTicks_ = 0;
    int64_t minExtendTicks_ = 0;
};

// ---------------------------------------------------------------------------
// MCU_trsync / TriggerDispatch / MCU_endstop (mcu.py port)
// ---------------------------------------------------------------------------

/**
 * @brief Upstream MCU_trsync: per-MCU trigger-sync state for one homing
 * session. Created by TriggerDispatch; not a PrinterObject.
 */
class McuTrsync {
public:
    McuTrsync(Mcu& mcu, TrDispatch& trdispatch);

    Mcu* getMcu() const { return &mcu_; }
    int getOid() const { return oid_; }
    uint32_t getCommandQueue() const { return cmdQueue_; }

    void addStepper(TriggerStepper* stepper);
    const std::vector<TriggerStepper*>& getSteppers() const {
        return steppers_;
    }

    /// Upstream _build_config (registered as config callback).
    void buildConfig();
    /// Upstream klippy:shutdown handler.
    void shutdown();

    /**
     * @brief Upstream start(print_time, report_offset,
     * trigger_completion, expire_timeout). Returns nothing; the shared
     * trigger completion is completed by the first trsync_state report
     * with can_trigger=0.
     */
    void start(double printTime, double reportOffset,
               const Completion<bool>& triggerCompletion,
               double expireTimeout);

    /// Upstream set_home_end_time.
    void setHomeEndTime(double homeEndTime);

    /// Upstream stop(): unregister, query trigger reason, notify steppers.
    /// Returns the device-reported trigger reason (REASON_*).
    Task<int> stop();

private:
    void handleTrsyncState(const ResponseParams& params);

    Mcu& mcu_;
    TrDispatch& trdispatch_;
    Reactor& reactor_;
    std::vector<TriggerStepper*> steppers_;
    TrDispatchMcu* trdispatchMcu_ = nullptr;
    int oid_ = 0;
    uint32_t cmdQueue_ = 0;

    std::optional<McuCommand> trsyncStartCmd_;
    std::optional<McuCommand> trsyncSetTimeoutCmd_;
    std::optional<McuCommand> trsyncTriggerCmd_;
    std::optional<McuQueryCommand> trsyncQueryCmd_;
    std::optional<McuCommand> stepperStopCmd_;

    std::optional<Completion<bool>> triggerCompletion_;
    std::shared_ptr<AsyncResponseHandle> responseTrsync_;
    std::optional<int64_t> homeEndClock_;
};

/**
 * @brief Upstream TriggerDispatch: owns the TrDispatch plus one
 * McuTrsync per participating MCU.
 */
class TriggerDispatch {
public:
    explicit TriggerDispatch(Mcu& mcu);

    int getOid() const { return trsyncs_.front()->getOid(); }
    uint32_t getCommandQueue() const {
        return trsyncs_.front()->getCommandQueue();
    }

    void addStepper(TriggerStepper* stepper);
    std::vector<TriggerStepper*> getSteppers() const;

    /**
     * @brief Upstream start(print_time): arms all trsyncs and the
     * trdispatch; returns the shared trigger completion (await it to
     * learn when any MCU triggered/timed out).
     */
    Completion<bool> start(double printTime);

    /// Upstream wait_end(end_time) — coroutine form (upstream blocks).
    Task<void> waitEnd(double endTime);

    /// Upstream stop(): returns the first error reason or res[0].
    Task<int> stop();

    TrDispatch& trdispatch() { return trdispatch_; }

private:
    Mcu& mcu_;
    TrDispatch trdispatch_;
    std::vector<std::unique_ptr<McuTrsync>> trsyncs_;
    std::optional<Completion<bool>> triggerCompletion_;
};

/**
 * @brief Upstream endstop duck-type shared by MCU_endstop and the
 * probe:z_virtual_endstop helper (klippy/extras/probe.py
 * HomingViaProbeHelper).  Only the virtual endstop overrides
 * getPositionEndstop() — upstream detects it via hasattr().
 */
class IEndstop {
public:
    virtual ~IEndstop() = default;
    /// Upstream endstop.add_stepper(stepper) — may be a no-op.
    virtual void addStepper(TriggerStepper* stepper) = 0;
    /// Upstream endstop.get_steppers().
    virtual std::vector<TriggerStepper*> getSteppers() const = 0;
    /// Upstream endstop.home_start — trigger completion (is_failure on
    /// comms timeout/abort).
    virtual Completion<bool> homeStart(double printTime, double sampleTime,
                                       int sampleCount, double restTime,
                                       bool triggered = true) = 0;
    /// Upstream endstop.home_wait — returns trigger print time (0 abort).
    virtual Task<double> homeWait(double homeEndTime) = 0;
    /// Upstream endstop.query_endstop — inverted pin value.
    virtual Task<int> queryEndstop(double printTime) = 0;
    /// Upstream hasattr(endstop, 'get_position_endstop'): only the
    /// probe:z_virtual_endstop helper implements it.
    virtual std::optional<double> getPositionEndstop() const {
        return std::nullopt;
    }
};

/**
 * @brief Upstream MCU_endstop: endstop pin object created via
 * Mcu::setupPin("endstop", ...). Drives endstop_home sampling and the
 * trsync homing handshake.
 */
class McuEndstop : public PrinterObject, public IEndstop {
public:
    McuEndstop(Mcu& mcu, const PinParams& pinParams);

    Mcu* getMcu() const { return &mcu_; }
    void addStepper(TriggerStepper* stepper) override {
        dispatch_.addStepper(stepper);
    }
    std::vector<TriggerStepper*> getSteppers() const override {
        return dispatch_.getSteppers();
    }
    TriggerDispatch& dispatch() { return dispatch_; }
    int getOid() const { return oid_; }

    /**
     * @brief Upstream home_start: returns the trigger completion to
     * await (completed with is_failure when reason >= COMMS_TIMEOUT).
     */
    Completion<bool> homeStart(double printTime, double sampleTime,
                               int sampleCount, double restTime,
                               bool triggered = true) override;

    /// Upstream home_wait(home_end_time) — coroutine form.
    /// Returns the computed print time of the endstop hit (0 on abort).
    Task<double> homeWait(double homeEndTime) override;

    /// Upstream query_endstop(print_time) — coroutine form.
    /// Returns the (inverted) pin value.
    Task<int> queryEndstop(double printTime) override;

private:
    void buildConfig();

    Mcu& mcu_;
    std::string pinName_;
    int pullup_ = 0;
    int invert_ = 0;
    int oid_ = 0;
    int64_t restTicks_ = 0;
    TriggerDispatch dispatch_;

    std::optional<McuCommand> homeCmd_;
    std::optional<McuQueryCommand> queryCmd_;
};

} // namespace tether::klipper::host
