#pragma once

/**
 * @file VirtualSdcard.hpp
 * @brief Host2 virtual_sdcard — port of klippy/extras/virtual_sdcard.py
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
 *    stops.  Host2 g-code handlers are synchronous, so the pause flag is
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
    /// Upstream do_resume(): clear the pause flag and (re)start streaming.
    /// Throws CommandError("SD busy") while a print is active.
    void doResume();
    /// Upstream do_cancel(): stop streaming, close the file, note cancel.
    void doCancel();

    /// Upstream is_active(): a work handler is running.
    bool isActive() const { return workActive_; }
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
    /// Upstream _reset_file().
    void resetFile(GcodeCommand* gcmd);

    // -- G-code commands --------------------------------------------------------
    void cmdError(GcodeCommand& gcmd);
    void cmdM20(GcodeCommand& gcmd);
    void cmdM21(GcodeCommand& gcmd);
    void cmdM23(GcodeCommand& gcmd);
    void cmdM24(GcodeCommand& gcmd);
    void cmdM25(GcodeCommand& gcmd);
    void cmdM26(GcodeCommand& gcmd);
    void cmdM27(GcodeCommand& gcmd);
    void cmdSdcardResetFile(GcodeCommand& gcmd);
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
};

/// Register the 'virtual_sdcard' module (load_config singleton).
void registerVirtualSdcardModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
