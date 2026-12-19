#pragma once

/**
 * @file PrinterObject.hpp
 * @brief Base class for all master Klipper printer objects (port of the
 * PrinterObject concept in klippy.py / extras modules).
 *
 * Every object registered in Printer::objects derives from this.  Objects
 * are keyed by their full config section name (e.g. "output_pin fan").
 */

#include "Errors.hpp"
#include "StatusTypes.hpp"

#include <string>
#include <utility>

namespace tether::klipper::host {

class Printer;

class PrinterObject : public IStatusObject {
public:
    explicit PrinterObject(Printer* printer = nullptr) : printer_(printer) {}
    ~PrinterObject() override = default;

    Printer* getPrinter() const { return printer_; }

    /**@return true when this object provides a Klipper-style get_status(). */
    bool hasGetStatus() const override { return false; }

    /**
     * @brief get_status(eventtime) — override in status-capable objects.
     * @return deep by-value status snapshot.
     */
    StatusMap getStatus(double eventtime) override
    {
        (void)eventtime;
        return {};
    }

    /**
     * @brief stats(eventtime) — upstream statistics callback.
     * @return {available, stats-string}; available=false when unsupported.
     */
    virtual std::pair<bool, std::string> stats(double eventtime)
    {
        (void)eventtime;
        return {false, ""};
    }

    // -- Motion hooks used by GCodeDispatch::request_restart ---------------
    // Upstream calls these on the 'toolhead' object; they are no-ops on
    // objects that do not move (overridden by toolhead/stepper objects).

    /// Upstream toolhead.get_last_move_time (seconds since last move queued).
    virtual double getLastMoveTime() const { return 0.0; }
    /// Upstream toolhead.dwell: queue a dwell move.
    virtual void dwell(double seconds) { (void)seconds; }
    /// Upstream toolhead.wait_moves: wait for the move queue to drain.
    virtual void waitMoves() {}

    /**
     * @brief Upstream webhooks.call_remote_method — invoked by the
     * action_call_remote_method template action. Objects without remote
     * method support throw CommandError (which the action layer logs and
     * consumes, matching upstream's `except printer.command_error`).
     */
    virtual void callRemoteMethod(const std::string& method, StatusMap kwargs)
    {
        (void)method;
        (void)kwargs;
        throw CommandError("printer object does not support remote method "
                           "calls");
    }

    /**
     * @brief Pre-destruction hook invoked by ~Printer on every registered
     * object while all objects are still alive. Objects that hold
     * cross-object resources needing live peers at teardown (e.g.
     * DualCarriages restoring stepper kinematics through MCUStepper into
     * motion_queuing's SyncEmitters) release them here; the destructor
     * must then skip that work. Default: no-op.
     */
    virtual void preDestroy() {}

protected:
    Printer* printer_;
};

} // namespace tether::klipper::host
