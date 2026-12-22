#pragma once

/**
 * @file HostInstance.hpp
 * @brief Master production composition root (KLIPPER-PLAN R0).
 *
 * Owns the Reactor + Printer object graph and wires the upstream
 * klippy.py lifecycle: early printer objects (gcode, webhooks), the
 * pins/mcu phase-0 provider, config-section module loading, the
 * toolhead phase-1 provider, the klippy:mcu_identify / klippy:connect /
 * klippy:ready connect sequence, shutdown/restart/exit transitions, and
 * the post-run klippy:firmware_restart / klippy:disconnect events.
 *
 * This is the master counterpart of upstream klippy.py's `Printer` +
 * `main()` loop body for a single run; restart looping (new reactor +
 * printer per attempt) is the caller's responsibility, matching upstream
 * `main()`.
 */

#include "AllModules.hpp"
#include "GcodeDispatch.hpp"
#include "Mcu.hpp"
#include "Pins.hpp"
#include "Printer.hpp"
#include "Reactor.hpp"
#include "ToolHead.hpp"
#include "Webhooks.hpp"

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace tether::klipper::host {

class HostInstance {
public:
    struct Options {
        /// Upstream start_args (config_file, apiserver, debuginput, ...).
        StartArgs startArgs;
        /// Register every host module family (upstream imports all extras).
        bool registerAllModules = true;
        /// Per-MCU transport override (tests/loopback). Null = PipeTransport
        /// built from the section's serial/baud options.
        McuTransportFactory mcuTransportFactory;
        /// Additional module registration hook run after the standard set.
        std::function<void(ModuleRegistry&)> moduleRegistrar;
        /**
         * Programmatic motion-backend selection ("trapq" | "tether"),
         * forwarded to the ToolHead. Overrides the [printer]
         * motion_executor config key; empty = config/default (trapq).
         */
        std::optional<std::string> motionExecutor;
    };

    HostInstance();
    explicit HostInstance(Options options);
    ~HostInstance();

    HostInstance(const HostInstance&) = delete;
    HostInstance& operator=(const HostInstance&) = delete;

    Reactor& reactor() { return reactor_; }
    Printer& printer() { return printer_; }

    /**
     * Schedule the upstream _connect sequence as a reactor callback
     * (klippy.py registers it in Printer.__init__). Idempotent.
     */
    void start();

    /**
     * Upstream Printer.run(): enter the reactor loop, then perform the
     * post-run klippy:firmware_restart / klippy:disconnect events.
     * Returns the upstream run_result string ("exit" when unset).
     */
    std::string run();

    /// Convenience forwarder to Printer::requestExit.
    void requestExit(const std::string& result)
    {
        printer_.requestExit(result);
    }

private:
    /// Upstream Printer._connect stage 1: config load + mcu_identify.
    void connect();
    /// Staged connect poll: waits for async MCU identify/config before
    /// firing klippy:connect / klippy:ready (upstream _connect is fully
    /// synchronous; master serial I/O is reactor-driven). Returns the next
    /// poll waketime or Reactor::NEVER once the sequence finished.
    double connectPoll(double eventtime);
    /// All 'mcu*' printer objects (phase-0 provider registers them).
    std::vector<Mcu*> mcus();

    enum class ConnectStage { Idle, AwaitIdentify, AwaitConfig };

    Options options_;
    Reactor reactor_;
    Printer printer_;
    CallbackHandle connectHandle_;
    TimerHandle connectPollTimer_;
    ConnectStage connectStage_ = ConnectStage::Idle;
    bool connectHandlersSent_ = false;
    bool started_ = false;
};

} // namespace tether::klipper::host
