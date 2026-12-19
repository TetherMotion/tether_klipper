#pragma once

/**
 * @file KlippyServerMaster.hpp
 * @brief Bridge attaching a master Printer to a klippy::KlippyServer.
 *
 * KlippyServer is the Moonraker-oriented service layer (UDS + HTTP API:
 * objects/*, printer/*, files, job history, users).  Historically its
 * printer-object registry was populated by the legacy KlippyInstance
 * facade.  This bridge makes objects_ mirror the master object registry
 * instead, so the whole server surface serves master state:
 *
 *   - objects/list|query|subscribe report master get_status() snapshots
 *     (upstream objects/* semantics, registration order);
 *   - gcode/script, printer/gcode/restart|firmware_restart and
 *     printer/emergency_stop dispatch through master GCodeDispatch;
 *   - printer/{start,cancel,pause,resume} route through the real klippy
 *     commands (SDCARD_PRINT_FILE/M24, CANCEL_PRINT, PAUSE, RESUME);
 *   - bed_mesh/dump_mesh and query_endstops/status call the master
 *     modules directly (the facade handlers would read phantom state);
 *   - g-code responses (// and !! lines) are forwarded to
 *     KlippyServer::emitGcodeResponse for WS/UDS subscribers;
 *   - printer state is synced from master (print_stats state +
 *     Printer::stateMessage category) on a reactor timer.
 *
 * Threading: KlippyServer endpoints run on UDS/HTTP threads, not the
 * master reactor thread.  Actions that touch master coroutines are posted
 * through Reactor::post; status reads happen on the calling thread
 * (same cross-thread read profile the facade objects had).
 *
 * Lifetime: every callback the bridge installs (reactor timer, posted
 * g-code dispatch, g-code output forwarding, server endpoint handlers)
 * is guarded by a shared alive-flag, so the bridge may be destroyed in
 * any order relative to the KlippyServer, master Printer and Reactor —
 * pending callbacks become no-ops instead of touching freed state.
 * (The master Printer itself must still outlive any in-flight work it
 * owns, which is the normal klippy lifetime contract.)
 */

#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/klippy/KlippyServer.hpp"
#include "tether/klipper/klippy/PrinterObject.hpp"

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace tether::klipper::host {
class Printer;
class GcodeDispatch;
class BedMesh;
} // namespace tether::klipper::host

namespace tether::klipper::klippy {

class KlippyServerMaster {
public:
    /**
     * @brief Attach @p server to master @p printer.
     *
     * Registers status-object adapters for every master object exposing
     * get_status(), wires the g-code/print-control endpoints, forwards
     * g-code responses, and starts reactor-timer state sync.  Call
     * syncObjects() again after master config (re)loads if objects are
     * registered after construction.
     */
    KlippyServerMaster(KlippyServer& server, host::Printer& printer);
    ~KlippyServerMaster();

    KlippyServerMaster(const KlippyServerMaster&) = delete;
    KlippyServerMaster& operator=(const KlippyServerMaster&) = delete;

    /**
     * @brief Mirror the master object registry into server.objects_.
     *
     * Removes every registered object not backed by a master get_status
     * object, then registers adapters in master lookup_objects() order
     * (upstream objects/list order).  Module endpoints
     * (pause_resume/*, bed_mesh/dump_mesh, query_endstops/status) are
     * re-synced afterwards.
     */
    void syncObjects();

    /**
     * @brief One-shot printer-state sync (also driven by an internal
     * reactor timer).  Public so tests/consumers without a running
     * reactor can drive it manually.
     */
    void syncState();

private:
    /// Facade PrinterObject adapter over a master status object.
    class MasterStatusObject;

    /// State shared with every installed callback; `alive` flips false
    /// in ~KlippyServerMaster so out-of-order destruction degrades to
    /// no-ops rather than UAF.
    struct BridgeState {
        bool alive = true;
        /// runScript tasks are reactor-thread objects; only touched
        /// inside Reactor::post callbacks.
        std::vector<host::Task<void>> scriptTasks;
    };

    void syncEndpoints();
    void wireGcodeOutput();
    void dispatchScript(const std::string& script);
    JsonValue handlePrintStart(const JsonValue& params);
    JsonValue handlePrintControl(const char* script);
    JsonValue handleBedMeshDumpMesh(const JsonValue& params);
    JsonValue handleQueryEndstopsStatus(const JsonValue& params);

    /**
     * @brief Wrap @p fn so endpoint calls landing after
     * ~KlippyServerMaster return an error instead of dereferencing the
     * dead bridge (KlippyServer may outlive the bridge).
     */
    template <typename F>
    EndpointHandler guarded(F&& fn)
    {
        auto st = state_;
        return [this, st, fn = std::forward<F>(fn)](
                   const JsonValue& p) mutable {
            if (!st->alive) {
                std::map<std::string, JsonValue> err;
                err["error"] = JsonValue("klippy bridge destroyed");
                return JsonValue(err);
            }
            return fn(p);
        };
    }

    KlippyServer& server_;
    host::Printer& printer_;
    host::GcodeDispatch* gcode_ = nullptr;
    host::TimerHandle stateTimer_;
    std::shared_ptr<BridgeState> state_ = std::make_shared<BridgeState>();
};

} // namespace tether::klipper::klippy
