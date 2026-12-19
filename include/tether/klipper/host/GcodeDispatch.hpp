#pragma once

/**
 * @file GcodeDispatch.hpp
 * @brief Master G-code dispatcher and gcode_io (KLIPPY-010), porting
 * klippy/gcode.py GCodeDispatch + GCodeIO.
 */

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class GcodeDispatch;

/// Command handler signature (upstream func(gcmd)).
using GcodeHandler = std::function<void(GcodeCommand& gcmd)>;
/// Coroutine command handler used by commands that must cooperatively wait.
using AsyncGcodeHandler = std::function<Task<void>(GcodeCommand& gcmd)>;
/// Registered output callback (upstream output_callbacks).
using GcodeOutputCallback = std::function<void(const std::string& msg)>;

/**
 * @brief Either-kind handler bundle returned by takeCommand — the port
 * of upstream register_command(name, None)'s kind-agnostic return
 * value. Exactly one of sync/async is set.
 */
struct CommandRegistration {
    GcodeHandler sync;
    AsyncGcodeHandler async;
    /// True when the taken registration also lived in the not-ready
    /// (base) handler maps (upstream when_not_ready=True).
    bool whenNotReady = false;
};

/// Invoke a handler obtained from takeCommand: async handlers are
/// awaited, sync handlers run inline (matching dispatch precedence).
Task<void> invokeCommandHandler(const CommandRegistration& h,
                                GcodeCommand& gcmd);

/// Upstream GCodeDispatch — the 'gcode' printer object.
class GcodeDispatch : public PrinterObject, public IGcodeResponder {
public:
    explicit GcodeDispatch(Printer& printer);

    // -- PrinterObject ------------------------------------------------------
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    // -- IGcodeResponder ------------------------------------------------------
    void respondRaw(const std::string& msg) override;
    void respondInfo(const std::string& msg, bool log = true) override;

    // -- Registration ---------------------------------------------------------

    /// Upstream is_traditional_gcode: letter + digit command name.
    static bool isTraditionalGcode(const std::string& cmd);

    /**
     * Upstream register_command. Extended (non-traditional) commands are
     * automatically wrapped with _get_extended_params. Pass an empty
     * GcodeHandler to unregister (upstream func=None); returns the previous
     * handler.
     */
    GcodeHandler registerCommand(
        const std::string& cmd, GcodeHandler func,
        bool whenNotReady = false,
        std::optional<std::string> desc = std::nullopt);

    /// Coroutine variant of register_command for handlers that may suspend.
    void registerAsyncCommand(
        const std::string& cmd, AsyncGcodeHandler func,
        bool whenNotReady = false,
        std::optional<std::string> desc = std::nullopt);

    /// Upstream register_mux_command. `value` of std::nullopt registers
    /// the Python-None entry (used when the key parameter is optional).
    void registerMuxCommand(const std::string& cmd, const std::string& key,
                            std::optional<std::string> value, GcodeHandler func,
                            std::optional<std::string> desc = std::nullopt);
    /// Coroutine variant of register_mux_command.
    void registerAsyncMuxCommand(
        const std::string& cmd, const std::string& key,
        std::optional<std::string> value, AsyncGcodeHandler func,
        std::optional<std::string> desc = std::nullopt);

    /**
     * Move the handler registered for @p from to @p to, preserving its
     * sync/async kind and ready/base placement.  This is the
     * rename_existing primitive (upstream register_command(name, None)
     * followed by register_command(new_name, old_cmd)): the sync-only
     * registerCommand lookup cannot return async handlers such as
     * PAUSE/CANCEL_PRINT.  Throws ConfigError if @p to is already
     * registered (upstream duplicate-command error); returns false when
     * @p from has no handler.
     */
    bool moveCommand(const std::string& from, const std::string& to);

    /**
     * Remove @p cmd's handler — of either kind, from the ready or the
     * not-ready maps — and return it. This is the unregister half of
     * upstream register_command(name, None) for wrappers that need the
     * previous handler regardless of sync/async kind (the sync-only
     * registerCommand lookup cannot return async handlers). Returns
     * std::nullopt when @p cmd has no handler.
     */
    std::optional<CommandRegistration> takeCommand(const std::string& cmd);

    const std::map<std::string, std::string>& getCommandHelp() const
    {
        return gcodeHelp_;
    }

    /**
     * All registered command names (sync + async, ready + not-ready
     * maps) plus mux command names, sorted.  Upstream equivalent of
     * `gcode._command_handlers` keys; used by the parity runner.
     */
    std::vector<std::string> registeredCommands() const;

    void registerOutputHandler(GcodeOutputCallback cb);

    // -- Dispatch ---------------------------------------------------------------

    /// Upstream _process_commands (public for GCodeIO). Synchronous
    /// commands complete before returning; a suspending command leaves the
    /// remainder of the batch in a dispatcher-owned coroutine. The returned
    /// completion fires when the whole batch has been processed.
    Completion<void> processCommands(const std::vector<std::string>& commands,
                                     bool needAck = true);

    /// Coroutine form of _process_commands used by run_script().
    Task<void> processCommandsAsync(std::vector<std::string> commands,
                                    bool needAck = true);

    /// Upstream run_script_from_command: no mutex, no acks.
    void runScriptFromCommand(const std::string& script);

    /// Upstream run_script: dispatch under the cooperative gcode mutex.
    Task<void> runScript(std::string script);

    /// Upstream get_mutex.
    ReactorMutex& getMutex() { return mutex_; }

    /// Upstream create_gcode_command (need_ack=false).
    std::shared_ptr<GcodeCommand>
    createGcodeCommand(const std::string& command,
                       const std::string& commandLine,
                       const ParamMap& params);

    /// True after klippy:ready until shutdown (upstream is_printer_ready).
    bool isPrinterReady() const { return isPrinterReady_; }

    // -- Builtin command handlers (upstream cmd_*) ------------------------------
    Task<void> cmdDefault(GcodeCommand& gcmd);
    Task<void> cmdMux(std::string command, GcodeCommand& gcmd);
    void cmdM110(GcodeCommand& gcmd);
    void cmdM112(GcodeCommand& gcmd);
    void cmdM115(GcodeCommand& gcmd);
    void requestRestart(const std::string& result);
    void cmdRestart(GcodeCommand& gcmd);
    void cmdFirmwareRestart(GcodeCommand& gcmd);
    void cmdEcho(GcodeCommand& gcmd);
    void cmdStatus(GcodeCommand& gcmd);
    void cmdHelp(GcodeCommand& gcmd);

private:
    using HandlerMap = std::map<std::string, GcodeHandler>;
    using AsyncHandlerMap = std::map<std::string, AsyncGcodeHandler>;
    /// Upstream mux_commands values dict; insertion-ordered, nullopt key
    /// models the Python None entry (optional-key mux commands).
    struct MuxEntry {
        std::string key;
        std::vector<std::pair<std::optional<std::string>, AsyncGcodeHandler>>
            values;
    };

    Printer& printer_;
    bool isPrinterReady_ = false;
    bool isFileInput_ = false;
    ReactorMutex mutex_;
    std::vector<GcodeOutputCallback> outputCallbacks_;
    HandlerMap baseHandlers_;
    HandlerMap readyHandlers_;
    const HandlerMap* activeHandlers_ = nullptr;
    AsyncHandlerMap baseAsyncHandlers_;
    AsyncHandlerMap readyAsyncHandlers_;
    const AsyncHandlerMap* activeAsyncHandlers_ = nullptr;
    std::vector<Task<void>> activeCommandTasks_;
    std::map<std::string, MuxEntry> muxCommands_;
    std::map<std::string, std::string> gcodeHelp_;
    StatusMap statusCommands_;

    Task<void> runCommandBatch(std::vector<std::string> commands,
                               bool needAck, Completion<void> done);
    void handleReady();
    void handleShutdown();
    void handleDisconnect();
    void buildStatusCommands();
    void respondState(const std::string& state);
    void respondError(const std::string& msg);
    void getExtendedParams(GcodeCommand& gcmd);

    friend class GcodeIO;
};

/// Upstream GCodeIO — the 'gcode_io' printer object (PTY/file input).
class GcodeIO : public PrinterObject {
public:
    explicit GcodeIO(Printer& printer);
    ~GcodeIO() override;

    // -- PrinterObject --------------------------------------------------------
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream stats(): gcodein byte counter.
    std::pair<bool, std::string> stats(double eventtime) override;

private:
    Printer& printer_;
    GcodeDispatch* gcode_ = nullptr;
    ReactorMutex* gcodeMutex_ = nullptr;
    int fd_ = -1;
    bool isPrinterReady_ = false;
    bool isProcessingData_ = false;
    bool isFileInput_ = false;
    bool pipeIsActive_ = true;
    FdHandle fdHandle_;
    std::string partialInput_;
    std::vector<std::string> pendingCommands_;
    Task<void> processPendingTask_;
    uint64_t bytesRead_ = 0;
    std::deque<std::pair<double, std::string>> inputLog_;

    void handleReady();
    void handleShutdown();
    void handleAnalyzeShutdown(const EventArgs& args);
    void processData(double eventtime);
    Task<void> processPendingCommands();
    void respondRaw(const std::string& msg);
    void doDebuginputExit();
};

/// Upstream add_early_printer_objects: registers 'gcode' and 'gcode_io'.
void addEarlyPrinterObjects(Printer& printer);

} // namespace tether::klipper::host
