// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file HostInstance.cpp
 * @brief Master composition root — upstream klippy.py lifecycle port.
 */

#include "tether/klipper/host/HostInstance.hpp"

#include <exception>
#include <string>
#include <utility>

namespace tether::klipper::host {
namespace {

// Upstream klippy.py message_ready (kMessageRestart/kMessageReady text is
// shared via Printer.cpp's connect-failure mapping).
constexpr const char* kMessageReady = "Printer is ready";

/// Next staged-connect poll wake time.
constexpr double kConnectPollInterval = 0.02;

} // namespace

HostInstance::HostInstance() : HostInstance(Options()) {}

HostInstance::HostInstance(Options options)
    : options_(std::move(options)),
      printer_(reactor_, options_.startArgs)
{
    // Upstream Printer.__init__ registers the _connect reactor callback;
    // start() materializes it (kept separate so tests can drive the
    // reactor manually before connecting).
    if (options_.registerAllModules)
        registerAllKlipperModules(printer_.moduleRegistry());
    if (options_.moduleRegistrar)
        options_.moduleRegistrar(printer_.moduleRegistry());

    // Upstream Printer.__init__: gcode + webhooks early printer objects.
    addEarlyPrinterObjects(printer_);
    addEarlyPrinterObjectsWebhooks(printer_);

    // Upstream _read_config object providers: pins+mcu before sections,
    // toolhead (+ default modules) after sections.
    printer_.addObjectProvider(
        0, [this](ConfigWrapper& config) {
            addPrinterObjectsPins(config);
            addPrinterObjectsMcu(config, options_.mcuTransportFactory);
        });
    printer_.addObjectProvider(1, [this](ConfigWrapper& config) {
        addPrinterObjectsToolhead(config, options_.motionExecutor);
    });

    // Upstream reactor.run() exception path: a fatal callback error
    // becomes a printer shutdown, then the run loop observes run_result.
    reactor_.setErrorHandler([this](std::exception_ptr ep) {
        try
        {
            if (ep)
                std::rethrow_exception(ep);
        }
        catch (const std::exception& e)
        {
            std::fprintf(stderr, "[reactor] exception: %s\n", e.what());
        }
        catch (...)
        {
            std::fprintf(stderr, "[reactor] unknown exception\n");
        }
        try
        {
            printer_.invokeShutdown("Unhandled exception during run");
        }
        catch (...)
        {
        }
    });
}

HostInstance::~HostInstance() = default;

void HostInstance::start()
{
    if (started_)
        return;
    started_ = true;
    connectHandle_ = reactor_.registerCallback([this](double) { connect(); });
}

std::string HostInstance::run()
{
    start();
    reactor_.run();

    // Upstream Printer.run() post-run events.
    const auto result = printer_.runResult();
    try
    {
        if (result && *result == exit_reason::kFirmwareRestart)
            printer_.sendEvent("klippy:firmware_restart");
        printer_.sendEvent("klippy:disconnect");
    }
    catch (...)
    {
    }

    if (reactor_.lastError() && !printer_.runResult())
        printer_.requestExit(exit_reason::kErrorExit);
    return printer_.runResult().value_or(exit_reason::kExit);
}

std::vector<Mcu*> HostInstance::mcus()
{
    std::vector<Mcu*> out;
    for (auto& [name, obj] : printer_.lookupObjects()) {
        (void)name;
        if (auto* m = dynamic_cast<Mcu*>(obj.get()))
            out.push_back(m);
    }
    return out;
}

void HostInstance::connect()
{
    // Upstream Printer._connect stage 1: config load + klippy:mcu_identify.
    // Serial identify/dictionary download is asynchronous in master, so
    // klippy:connect and klippy:ready are deferred to connectPoll().
    try
    {
        printer_.readConfig();
        printer_.sendEvent("klippy:mcu_identify");
    }
    catch (...)
    {
        reportConnectFailure(printer_, std::current_exception());
        return;
    }
    connectStage_ = ConnectStage::AwaitIdentify;
    connectPollTimer_ = reactor_.registerTimer(
        [this](double now) { return connectPoll(now); },
        reactor_.monotonic() + kConnectPollInterval);
}

double HostInstance::connectPoll(double eventtime)
{
    const double nextWake = eventtime + kConnectPollInterval;
    if (connectStage_ == ConnectStage::Idle)
        return Reactor::NEVER;
    const auto mcus = this->mcus();

    if (connectStage_ == ConnectStage::AwaitIdentify)
    {
        // klippy:connect handlers look up MCU commands in the data
        // dictionary; upstream downloads it synchronously inside
        // _connect.  Wait for every MCU's identify handshake first.
        bool allIdentified = true;
        for (Mcu* m : mcus)
            allIdentified = allIdentified && m->isSerialConnected();
        if (!allIdentified)
            return nextWake;
        // Upstream runs each MCU's _connect — the full get_config
        // exchange — synchronously before any module klippy:connect
        // handler.  Query sends are asynchronous in master, so kick
        // every MCU's exchange here and dispatch klippy:connect only
        // after all exchanges complete (AwaitConfig below).
        connectStage_ = ConnectStage::AwaitConfig;
        try
        {
            for (Mcu* m : mcus)
                m->startConnectExchange();
        }
        catch (...)
        {
            reportConnectFailure(printer_, std::current_exception());
            connectStage_ = ConnectStage::Idle;
            return Reactor::NEVER;
        }
        // The config exchange completes asynchronously; keep polling.
        return nextWake;
    }

    if (connectStage_ == ConnectStage::AwaitConfig)
    {
        // Upstream _connect returns once every MCU's get_config exchange
        // completed; module klippy:connect handlers then run before
        // klippy:ready under assert_no_pause.
        for (Mcu* m : mcus) {
            if (!m->isConfigDone())
                return nextWake;
        }
        if (!connectHandlersSent_)
        {
            connectHandlersSent_ = true;
            try
            {
                printer_.sendEventWhile(
                    "klippy:connect",
                    [this] {
                        return printer_.stateMessage().second == "startup";
                    });
            }
            catch (...)
            {
                reportConnectFailure(printer_, std::current_exception());
                connectStage_ = ConnectStage::Idle;
                return Reactor::NEVER;
            }
            return nextWake;
        }
        connectStage_ = ConnectStage::Idle;
    }

    // Ready transition: upstream _set_state(message_ready) then the
    // klippy:ready handlers under assert_no_pause.
    try
    {
        printer_.setState(kMessageReady);
        auto guard = reactor_.assertNoPause();
        printer_.sendEventWhile(
            "klippy:ready",
            [this] { return printer_.stateMessage().second == "ready"; });
    }
    catch (const std::exception& e)
    {
        printer_.invokeShutdown(std::string("Internal error during ready "
                                            "callback: ") +
                                e.what());
    }
    catch (...)
    {
        printer_.invokeShutdown(
            "Internal error during ready callback: unknown");
    }
    return Reactor::NEVER;
}

} // namespace tether::klipper::host
