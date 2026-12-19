#pragma once

/**
 * @file VirtualSdcard.hpp
 * @brief Master virtual_sdcard — port of klippy/extras/virtual_sdcard.py
 * (KLIPPY-037): stream host g-code files through the gcode dispatcher.
 *
 * Reactor-native port notes:
 *  - upstream's aio_executor thread is replaced by bounded synchronous
 *    std::ifstream reads (8 KiB chunks, local filesystem); see
 *    AioExecutor.hpp for the rationale.
 *  - upstream's reactor timer work_handler becomes a Task<void>
 *    coroutine; gcode mutex contention is polled with test() + a 50 ms
 *    sleepUntil, matching upstream's reactor.pause(+0.050) retry.
 *  - upstream do_pause()/do_cancel() block the reactor until streaming
 *    stops.  Master g-code handlers are synchronous, so the pause flag is
 *    set and the coroutine exits on its next yield; an epoch counter
 *    suppresses the coroutine's print_stats note when reset/cancel
 *    already finalized the stats (upstream ordering is preserved by the
 *    callers invoking note_pause/note_cancel themselves).
 */

#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class AioExecutor;
class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;
class Printer;
class PrinterGCodeMacro;
class PrintStats;

/// Upstream virtual_sdcard.VirtualSD — registered as the
/// 'virtual_sdcard' printer object by the `virtual_sdcard` config module.
class VirtualSdcard : public PrinterObject {
public:
    explicit VirtualSdcard(ConfigWrapper& config);
    ~VirtualSdcard() override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    /// Upstream stats(): "sd_pos=%d" while streaming.
    std::pair<bool, std::string> stats(double eventtime) override;

    // -- Upstream public API (used by pause_resume) --------------------------
    /// Upstream do_pause(): request the work handler to stop dispatching.
    /// Returns immediately; the coroutine exits on its next yield (see
    /// file header for the synchronous-handler rationale).
    void doPause();
    /// Upstream do_pause() blocking form for async callers: sets the
    /// flag and suspends until the work handler has actually exited —
    /// upstream's `while work_timer is not None and not cmd_from_sd`
    /// busy-wait.  Returns without waiting when idle or when invoked
    /// mid-dispatch from the sd card itself (upstream's deadlock
    /// escape: `cmd_from_sd` short-circuits the wait).
    Task<void> pauseTask();
    /// Upstream do_resume(): clear the pause flag and (re)start streaming.
    /// Throws CommandError("SD busy") while a print is active.
    void doResume();
    /// Upstream do_cancel() blocking form: awaits streaming stop (like
    /// upstream do_pause inside do_cancel), then closes + note_cancel.
    /// When invoked mid-dispatch from sd, upstream's do_pause returns
    /// immediately and the work handler's exit path records
    /// note_complete after note_cancel — replicated by leaving the
    /// epoch untouched in that case.
    Task<void> cancelTask();

    /// Upstream is_active(): a work handler is running or pending
    /// (upstream checks work_timer is not None — covers the
    /// resume-requested-but-not-yet-dispatched window too).
    bool isActive() const { return workActive_ || !workTask_.done(); }
    /// Upstream is_cmd_from_sd().
    bool isCmdFromSd() const { return cmdFromSd_; }
    /// Upstream get_file_position() (next_file_position).
    uint64_t getFilePosition() const { return nextFilePosition_; }
    /// Upstream set_file_position(pos).
    void setFilePosition(uint64_t pos) { nextFilePosition_ = pos; }

    /**
     * @brief Upstream get_file_list(check_subdirs) — public wrapper used
     * by palette2's O50 handler (upstream calls it with gcmd=None).
     * Returns (relative-name, size) pairs sorted case-insensitively.
     */
    std::vector<std::pair<std::string, uint64_t>>
    fileList(bool checkSubdirs)
    {
        return getFileList(checkSubdirs, nullptr);
    }

private:
    // -- File list / load -----------------------------------------------------
    /// Upstream get_file_list(check_subdirs).
    /// Returns (relative-name, size) pairs sorted case-insensitively.
    std::vector<std::pair<std::string, uint64_t>>
    getFileList(bool checkSubdirs, GcodeCommand* gcmd);
    /// Upstream _load_file(gcmd, filename, check_subdirs).
    void loadFile(GcodeCommand& gcmd, const std::string& filename,
                  bool checkSubdirs);
    /// Upstream _reset_file() — synchronous path for M23 /
    /// SDCARD_PRINT_FILE (upstream's inner do_pause() is a no-op there
    /// because of the preceding busy check).
    void resetFile(GcodeCommand* gcmd);
    /// Async _reset_file() for SDCARD_RESET_FILE — awaits the work
    /// handler like upstream's blocking do_pause().
    Task<void> resetFileTask();
    /// Shared _reset_file() tail (positions, stats.reset, event).
    void resetFileTail();

    // -- G-code commands --------------------------------------------------------
    void cmdError(GcodeCommand& gcmd);
    void cmdM20(GcodeCommand& gcmd);
    void cmdM21(GcodeCommand& gcmd);
    void cmdM23(GcodeCommand& gcmd);
    void cmdM24(GcodeCommand& gcmd);
    Task<void> cmdM25Task(GcodeCommand& gcmd);
    void cmdM26(GcodeCommand& gcmd);
    void cmdM27(GcodeCommand& gcmd);
    Task<void> cmdSdcardResetFileTask(GcodeCommand& gcmd);
    void cmdSdcardPrintFile(GcodeCommand& gcmd);

    // -- Lifecycle / events -----------------------------------------------------
    void handleAnalyzeShutdown(const EventArgs& args);
    StatusValue handleDebuginputExit(const EventArgs& args);

    // -- Background work ---------------------------------------------------------
    /// Upstream work_handler, as a coroutine.
    Task<void> workHandler();
    void closeFile();
    /// Read up to 8192 bytes and split into dispatchable lines.
    /// Returns false on EOF/error (upstream read() empty/exception).
    bool readChunk(std::deque<std::string>& lines, std::string& partial);

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    PrintStats* printStats_ = nullptr;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    std::shared_ptr<AioExecutor> executor_;
    std::string onErrorTemplate_;
    std::string sdcardDir_;

    std::ifstream file_;
    bool fileOpen_ = false;
    /// Upstream current_file.name — the resolved path for file_path().
    std::string filePath_;

    uint64_t filePosition_ = 0;
    uint64_t fileSize_ = 0;
    uint64_t nextFilePosition_ = 0;

    bool mustPauseWork_ = false;
    bool cmdFromSd_ = false;
    bool workActive_ = false;
    /// Bumped by reset/cancel to suppress the coroutine's stats note.
    uint64_t workEpoch_ = 0;
    Task<void> workTask_;
    /// pauseTask() waiters, completed by the work handler on exit.
    std::vector<std::shared_ptr<Completion<void>>> pauseWaiters_;
    /// Complete and clear all pauseTask() waiters (work-handler exit).
    void signalPauseWaiters();
};

/// Register the 'virtual_sdcard' module (load_config singleton).
void registerVirtualSdcardModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
