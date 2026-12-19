#pragma once

/**
 * @file Printer.hpp
 * @brief Master Printer — port of klippy.py's Printer class: object
 * registry, config loading, events, lifecycle state, and shutdown.
 */

#include "ConfigWrapper.hpp"
#include "Errors.hpp"
#include "ModuleRegistry.hpp"
#include "PrinterObject.hpp"
#include "Reactor.hpp"
#include "StatusTypes.hpp"

#include <exception>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace tether::klipper::host {

class ConfigFile;
class PrinterConfig;
class ModuleRegistry;
struct ProbeResult;

/// Upstream klippy.py start_args keys (subset needed by master).
struct StartArgs {
    std::string configFile;
    std::string apiserver;
    std::string startReason = "startup";
    std::optional<std::string> debuginput;
    std::optional<std::string> debugoutput;
    std::optional<std::string> logFile;
    std::optional<int> gcodeFd;
    std::map<std::string, std::string> dictionary;
    std::string softwareVersion;
    std::string cpuInfo;
    std::string device;
    std::string linuxVersion;

    const std::string& operator[](const std::string& key) const
    {
        static const std::string empty;
        if (key == "config_file")
            return configFile;
        if (key == "apiserver")
            return apiserver;
        if (key == "start_reason")
            return startReason;
        if (key == "software_version")
            return softwareVersion;
        if (key == "cpu_info")
            return cpuInfo;
        if (key == "device")
            return device;
        if (key == "linux_version")
            return linuxVersion;
        auto it = dictionary.find(key);
        if (it != dictionary.end())
            return it->second;
        return empty;
    }
};

/// Upstream run_result / start_reason strings.
namespace exit_reason {
inline constexpr const char* kExit = "exit";
inline constexpr const char* kErrorExit = "error_exit";
inline constexpr const char* kRestart = "restart";
inline constexpr const char* kFirmwareRestart = "firmware_restart";
inline constexpr const char* kShutdown = "shutdown";
} // namespace exit_reason

/// Event callback argument vector (upstream send_event(*params)).
/// Handlers return a StatusValue (upstream handlers may return values,
/// e.g. gcode:debuginput_exit); void-equivalent handlers return statusNull().
using EventArgs = std::vector<StatusValue>;
using EventCallback = std::function<StatusValue(const EventArgs& args)>;

/// Hook invoked during _read_config at the upstream
/// `m.add_printer_objects(config)` / `add_early_printer_objects` points.
using ObjectProvider = std::function<void(ConfigWrapper& config)>;

class Printer {
public:
    Printer(Reactor& reactor, StartArgs startArgs);
    ~Printer();

    Reactor& reactor() { return reactor_; }
    const Reactor& reactor() const { return reactor_; }
    const StartArgs& startArgs() const { return startArgs_; }

    // -- Object registry -----------------------------------------------------

    /// Upstream add_object: throws ConfigError on duplicate names.
    void addObject(const std::string& name,
                   std::shared_ptr<PrinterObject> obj);

    /// Upstream lookup_object: throws ConfigError when missing.
    std::shared_ptr<PrinterObject> lookupObject(const std::string& name);
    /// Upstream lookup_object(name, None): nullptr when missing.
    std::shared_ptr<PrinterObject> lookupObject(const std::string& name,
                                                std::nullptr_t) noexcept;

    /// Upstream lookup_objects(module): insertion-ordered; bare module name
    /// first, then all 'module *' objects.
    std::vector<std::pair<std::string, std::shared_ptr<PrinterObject>>>
    lookupObjects(std::string_view module = {});

    /**
     * Upstream load_object: existing object -> return; else resolve module
     * by first section word, pick load_config (bare) or load_config_prefix
     * (suffixed), invoke factory, store under full section name.
     * Throws ConfigError when the module/factory is unavailable.
     */
    std::shared_ptr<PrinterObject> loadObject(ConfigWrapper& config,
                                              const std::string& section);
    /// Upstream load_object(..., default): returns fallback when the module
    /// cannot be loaded (fallback may be nullptr, modelling default=None).
    std::shared_ptr<PrinterObject> loadObject(
        ConfigWrapper& config, const std::string& section,
        const std::shared_ptr<PrinterObject>& fallback);
    std::shared_ptr<PrinterObject> loadObject(ConfigWrapper& config,
                                              const std::string& section,
                                              std::nullptr_t) noexcept;

    // -- Config loading --------------------------------------------------------

    /**
     * Upstream _read_config(): creates the 'configfile' object, parses the
     * main config (autosave + includes), runs registered object providers
     * at the upstream add_printer_objects points, loads every config
     * section through loadObject, then validates unused options.
     */
    void readConfig();

    /**
     * The 'configfile' printer object.  Set by readConfig(); falls back
     * to the object registry so manually assembled printers (tests,
     * embedders that addObject("configfile", ...) directly) resolve it
     * too — matching upstream lookup_object('configfile').
     */
    std::shared_ptr<PrinterConfig> configObject() const;

    /// Module registry used by loadObject.
    ModuleRegistry& moduleRegistry() { return registry_; }
    const ModuleRegistry& moduleRegistry() const { return registry_; }

    /**
     * Register a hook run at an upstream `add_printer_objects(config)`
     * point. phase 0 = early (pins/mcu position), 1 = late (toolhead).
     */
    void addObjectProvider(int phase, ObjectProvider provider);

    // -- Events -----------------------------------------------------------------

    void registerEventHandler(const std::string& event, EventCallback cb);
    /// Upstream send_event: invokes all handlers for `event` and returns
    /// their results in registration order (upstream returns a list).
    /// Const-ref because EventArgs is move-only; dispatch is synchronous.
    std::vector<StatusValue> sendEvent(const std::string& event,
                                       const EventArgs& args = {});
    /**
     * Upstream _connect's guarded dispatch for 'klippy:connect' and
     * 'klippy:ready': invoke handlers in registration order, stopping when
     * `continueWhile` reports false (upstream checks state_message between
     * handlers). Results are discarded, matching upstream `cb()`.
     */
    void sendEventWhile(const std::string& event,
                        const std::function<bool()>& continueWhile,
                        const EventArgs& args = {});

    /**
     * Upstream `probe:update_results` handlers may mutate the live
     * ProbeResult list in place (axis_twist_compensation rewrites bed_z
     * before the result is reported).  StatusValue EventArgs cannot
     * carry mutable C++ objects, so probed results are offered to
     * adjusters in registration order before the event snapshot is
     * built and before callers consume them — matching upstream's
     * post-dispatch state.
     */
    void addProbeResultAdjuster(
        std::function<void(std::vector<ProbeResult>&)> adjuster);
    void applyProbeResultAdjusters(std::vector<ProbeResult>& results) const;

    /// Upstream _set_state: replace startup/ready state message and apply
    /// the debuginput error_exit rule. Public for the host composition
    /// root's connect sequence.
    void setState(const std::string& msg);

    // -- Lifecycle / shutdown ------------------------------------------------------

    /// Upstream invoke_shutdown (synchronous, reactor thread).
    /// EventArgs is move-only (StatusValue), so details is taken by const
    /// reference and cloned internally for the analyze_shutdown event.
    void invokeShutdown(const std::string& msg,
                        const EventArgs& details = {});
    /// Upstream invoke_async_shutdown: posts invoke_shutdown to reactor.
    void invokeAsyncShutdown(const std::string& msg, EventArgs details = {});

    /// Upstream request_exit: record result (first wins) and stop reactor.
    void requestExit(const std::string& result);
    const std::optional<std::string>& runResult() const { return runResult_; }

    /// Upstream get_state_message -> {message, category}.
    std::pair<std::string, std::string> stateMessage() const;
    /**
     * Upstream update_error_msg(oldmsg, newmsg): replaces the state
     * message only when it still equals oldmsg and neither side is a
     * ready/startup sentinel.
     */
    void updateErrorMsg(const std::string& oldMsg,
                        const std::string& newMsg);
    bool isShutdown() const { return inShutdown_; }

    /**
     * Upstream passes the HomingMove object to homing:homing_move_begin/
     * end event handlers; StatusValue cannot carry arbitrary objects, so
     * the in-flight HomingMove is exposed through this slot instead
     * (nullptr when no homing move is active).
     */
    void* activeHomingMove() const { return activeHomingMove_; }
    void setActiveHomingMove(void* move) { activeHomingMove_ = move; }

    /**
     * Upstream send_event("homing:home_rails_begin/end", homing_state,
     * rails) passes live objects that StatusValue cannot carry, so the
     * in-flight Homing state and rail list are published through these
     * slots for the duration of the synchronous send_event dispatch
     * (nullptr when no homing is active).  The rails slot points at a
     * std::vector<GenericPrinterRail*> owned by the caller; consumers
     * (endstop_phase) cast it back.
     */
    void* activeHomingState() const { return activeHomingState_; }
    void setActiveHomingState(void* state) { activeHomingState_ = state; }
    const void* activeHomingRails() const { return activeHomingRails_; }
    void setActiveHomingRails(const void* rails)
    {
        activeHomingRails_ = rails;
    }

    /// Upstream set_rollover_info (bglogger hook; stores info, optional log).
    void setRolloverInfo(const std::string& name,
                         const std::optional<std::string>& info,
                         bool log = true);
    /// Upstream bglogger.set_rollover_info forwarding: when set, every
    /// setRolloverInfo call is mirrored to the callback (e.g. a
    /// KlippyFileLogger surviving printer restarts).
    void setRolloverInfoForwarder(
        std::function<void(const std::string&,
                           const std::optional<std::string>&)> fn)
    {
        rolloverForwarder_ = std::move(fn);
    }
    void setLogSink(std::function<void(const std::string&)> sink)
    {
        logSink_ = std::move(sink);
    }
    /// Emit a log line through the configured sink (no-op when unset).
    void log(const std::string& msg)
    {
        if (logSink_)
            logSink_(msg);
    }

private:
    /// hasDefault=false mirrors upstream default=sentinel (throw);
    /// hasDefault=true mirrors an explicit default (may be nullptr=None).
    std::shared_ptr<PrinterObject>
    loadObjectImpl(ConfigWrapper& config, const std::string& section,
                   bool hasDefault,
                   const std::shared_ptr<PrinterObject>& fallback);

    Reactor& reactor_;
    StartArgs startArgs_;

    // Ordered object store (upstream collections.OrderedDict).
    std::vector<std::pair<std::string, std::shared_ptr<PrinterObject>>> objects_;
    std::unordered_map<std::string, size_t> objectIndex_;

    std::unordered_map<std::string, std::vector<EventCallback>> eventHandlers_;
    std::vector<std::pair<int, ObjectProvider>> objectProviders_;
    std::vector<std::function<void(std::vector<ProbeResult>&)>>
        probeResultAdjusters_;

    std::string stateMessage_;
    bool inShutdown_ = false;
    void* activeHomingMove_ = nullptr;
    void* activeHomingState_ = nullptr;
    const void* activeHomingRails_ = nullptr;
    std::optional<std::string> runResult_;

    std::shared_ptr<PrinterConfig> config_;
    ModuleRegistry registry_;
    std::unordered_map<std::string, std::string> rolloverInfo_;
    std::function<void(const std::string&,
                       const std::optional<std::string>&)>
        rolloverForwarder_;
    std::function<void(const std::string&)> logSink_;

    // Recursion guard for load_object (upstream relies on Python recursion
    // limits; we fail cleanly instead of overflowing the stack).
    std::unordered_set<std::string> loading_;
};

/**
 * Upstream klippy.py Printer._connect except-chain: map a connect-phase
 * exception to the printer state message and the klippy:notify_mcu_error
 * event.  Shared by the composition root's synchronous connect stage and
 * by async MCU config callbacks whose errors surface outside _connect's
 * try block (upstream runs the whole exchange synchronously).
 */
void reportConnectFailure(Printer& printer, std::exception_ptr ep);

} // namespace tether::klipper::host
