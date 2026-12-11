#include "tether/klipper/host/VirtualSdcard.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <format>
#include <system_error>
#include <utility>

#include "tether/klipper/host/AioExecutor.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrintStats.hpp"
#include "tether/klipper/host/Reactor.hpp"

namespace tether::klipper::host {

namespace {

/// Upstream VALID_GCODE_EXTS (subdirectory walk only).
const char* kValidGcodeExts[] = {"gcode", "g", "gco"};

/// Upstream DEFAULT_ERROR_GCODE.
const char* kDefaultErrorGcode =
    "{% if 'heaters' in printer %}\n"
    "   TURN_OFF_HEATERS\n"
    "{% endif %}\n";

/// Coroutine sleep until an absolute reactor monotonic time
/// (upstream reactor.pause(waketime) yield point; same pattern as
/// ToolHead/Heaters).
Task<void> sleepUntil(Reactor& reactor, double wakeTime)
{
    Completion<void> done(reactor);
    // Capture done by value: the timer may fire after this coroutine's
    // frame (and its `done` local) is gone.
    reactor.registerTimer(
        [done](double) -> double {
            done.complete();
            return Reactor::NEVER;
        },
        wakeTime);
    co_await done;
}

/// Single reactor-turn yield (upstream reactor.pause(NOW) inside
/// work_handler after refilling the line batch).
Task<void> yieldOnce(Reactor& reactor)
{
    Completion<void> done(reactor);
    reactor.registerCallback([done](double) { done.complete(); });
    co_await done;
}

std::string expandUser(const std::string& path)
{
    if (path.size() > 1 && path[0] == '~' && path[1] == '/') {
        const char* home = std::getenv("HOME");
        if (home && *home)
            return std::string(home) + path.substr(1);
    }
    return path;
}

std::string lowerAscii(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

bool hasValidGcodeExt(const std::filesystem::path& p)
{
    // Upstream: ext = name[name.rfind('.')+1:] — case-sensitive
    // comparison against VALID_GCODE_EXTS.
    const std::string name = p.filename().string();
    const size_t dot = name.rfind('.');
    const std::string ext =
        dot == std::string::npos ? name : name.substr(dot + 1);
    for (const char* valid : kValidGcodeExts)
        if (ext == valid)
            return true;
    return false;
}

} // namespace

// ---------------------------------------------------------------------------
// VirtualSdcard
// ---------------------------------------------------------------------------

VirtualSdcard::VirtualSdcard(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();

    // Upstream: sd = config.get('path'); normpath(expanduser(sd))
    const std::string rawPath = config.get("path");
    sdcardDir_ = std::filesystem::path(expandUser(rawPath))
                     .lexically_normal()
                     .string();

    // Upstream: self.print_stats = printer.load_object(config, 'print_stats')
    auto psObj = printer_->loadObject(config, "print_stats");
    printStats_ = dynamic_cast<PrintStats*>(psObj.get());
    if (!printStats_)
        throw ConfigError(
            "virtual_sdcard requires a 'print_stats' object");

    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (!gcode_)
        throw ConfigError("virtual_sdcard requires the 'gcode' object");

    // Upstream: aio = printer.load_object(config, 'aio_executor');
    //           executor = aio.allocate_executor("virtual_sdcard")
    auto aioObj = printer_->loadObject(config, "aio_executor");
    auto* aio = dynamic_cast<AioExecutorDispatcher*>(aioObj.get());
    if (!aio)
        throw ConfigError(
            "virtual_sdcard requires an 'aio_executor' object");
    executor_ = aio->allocateExecutor("virtual_sdcard");

    // Upstream: gcode_macro.load_template(config, 'on_error_gcode', ...)
    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    auto* gcodeMacro = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (!gcodeMacro)
        throw ConfigError(
            "virtual_sdcard requires a 'gcode_macro' object");
    onErrorTemplate_ = gcodeMacro->loadTemplate(
        config, "on_error_gcode", kDefaultErrorGcode);
    gcodeMacro_ = gcodeMacro;

    // Register commands (upstream cmd_* names).
    gcode_->registerCommand("M20", [this](GcodeCommand& g) { cmdM20(g); });
    gcode_->registerCommand("M21", [this](GcodeCommand& g) { cmdM21(g); });
    gcode_->registerCommand("M23", [this](GcodeCommand& g) { cmdM23(g); });
    gcode_->registerCommand("M24", [this](GcodeCommand& g) { cmdM24(g); });
    // M25 blocks in upstream do_pause() until the work handler exits —
    // async so the wait suspends instead of stalling the reactor.
    gcode_->registerAsyncCommand(
        "M25",
        [this](GcodeCommand& g) -> Task<void> { return cmdM25Task(g); },
        false, "Pause SD print");
    gcode_->registerCommand("M26", [this](GcodeCommand& g) { cmdM26(g); });
    gcode_->registerCommand("M27", [this](GcodeCommand& g) { cmdM27(g); });
    for (const char* cmd : {"M28", "M29", "M30"})
        gcode_->registerCommand(
            cmd, [this](GcodeCommand& g) { cmdError(g); });
    // SDCARD_RESET_FILE's upstream _reset_file() blocks in do_pause()
    // while a print streams (no preceding busy check) — async for the
    // same reason as M25.
    gcode_->registerAsyncCommand(
        "SDCARD_RESET_FILE",
        [this](GcodeCommand& g) -> Task<void> { return cmdSdcardResetFileTask(g); },
        false, "Clears a loaded SD File. Stops the print if necessary");
    gcode_->registerCommand(
        "SDCARD_PRINT_FILE",
        [this](GcodeCommand& g) { cmdSdcardPrintFile(g); },
        false,
        "Loads a SD file and starts the print.  May include files in "
        "subdirectories.");

    printer_->registerEventHandler(
        "klippy:analyze_shutdown",
        [this](const EventArgs& args) -> StatusValue {
            handleAnalyzeShutdown(args);
            return statusNull();
        });
    printer_->registerEventHandler(
        "gcode:debuginput_exit",
        [this](const EventArgs& args) -> StatusValue {
            return handleDebuginputExit(args);
        });
}

VirtualSdcard::~VirtualSdcard()
{
    // Release pauseTask() waiters so a shutdown mid-print cannot leave
    // a command coroutine suspended forever.
    signalPauseWaiters();
    // A suspended workTask_ is destroyed with the frame; pending
    // Completion waiters are skipped safely (dead-waiter handoff).
}

// -- File list ---------------------------------------------------------------

std::vector<std::pair<std::string, uint64_t>>
VirtualSdcard::getFileList(bool checkSubdirs, GcodeCommand* gcmd)
{
    (void)gcmd;
    std::vector<std::pair<std::string, uint64_t>> out;
    std::error_code ec;
    const std::filesystem::path root(sdcardDir_);
    try {
        if (checkSubdirs) {
            // Upstream os.walk(followlinks=True): every regular file with
            // a valid gcode extension, path relative to the sd root.
            for (std::filesystem::recursive_directory_iterator it(
                     root, std::filesystem::directory_options::follow_directory_symlink,
                     ec),
                 end;
                 !ec && it != end; it.increment(ec)) {
                if (!it->is_regular_file(ec))
                    continue;
                if (!hasValidGcodeExt(it->path()))
                    continue;
                std::string rel = it->path().lexically_relative(root).generic_string();
                // Upstream os.walk includes dotfiles in the recursive
                // listing (only the flat M20/M23 listing skips them).
                uint64_t size = 0;
                auto sz = it->file_size(ec);
                if (!ec)
                    size = sz;
                out.emplace_back(std::move(rel), size);
            }
            std::sort(out.begin(), out.end(),
                      [](const auto& a, const auto& b) {
                          return lowerAscii(a.first) < lowerAscii(b.first);
                      });
            return out;
        }
        for (const auto& entry :
             std::filesystem::directory_iterator(root, ec)) {
            if (ec)
                break;
            std::string fname = entry.path().filename().string();
            if (fname.empty() || fname.front() == '.')
                continue;
            if (!entry.is_regular_file(ec))
                continue;
            uint64_t size = 0;
            auto sz = entry.file_size(ec);
            if (!ec)
                size = sz;
            out.emplace_back(std::move(fname), size);
        }
    } catch (...) {
        throw CommandError("Unable to get file list");
    }
    if (ec)
        throw CommandError("Unable to get file list");
    std::sort(out.begin(), out.end(),
              [](const auto& a, const auto& b) {
                  return lowerAscii(a.first) < lowerAscii(b.first);
              });
    return out;
}

// -- File load / reset --------------------------------------------------------

void VirtualSdcard::loadFile(GcodeCommand& gcmd, const std::string& filename,
                             bool checkSubdirs)
{
    auto files = getFileList(checkSubdirs, &gcmd);

    // Upstream: exact match first, then case-insensitive lookup.
    std::string resolved;
    bool found = false;
    for (const auto& [fname, size] : files) {
        if (fname == filename) {
            resolved = fname;
            found = true;
            break;
        }
    }
    if (!found) {
        const std::string lower = lowerAscii(filename);
        for (const auto& [fname, size] : files) {
            if (lowerAscii(fname) == lower) {
                resolved = fname;
                found = true;
                break;
            }
        }
    }
    if (!found)
        throw CommandError("Unable to open file");

    const std::string fullPath =
        (std::filesystem::path(sdcardDir_) / resolved).string();

    // Upstream wraps io.open in the aio executor; our executor runs
    // inline (bounded local I/O — see AioExecutor.hpp).
    auto opened = executor_->submit([&fullPath]() {
        std::ifstream f(fullPath, std::ios::binary);
        return f;
    });
    if (!opened.is_open())
        throw CommandError("Unable to open file");

    opened.seekg(0, std::ios::end);
    const std::streamoff endPos = opened.tellg();
    if (endPos < 0)
        throw CommandError("Unable to open file");
    opened.clear();
    opened.seekg(0, std::ios::beg);

    const uint64_t fsize = static_cast<uint64_t>(endPos);

    gcmd.responder()->respondRaw(
        std::format("File opened:{} Size:{}", filename, fsize));
    gcmd.responder()->respondRaw("File selected");

    file_ = std::move(opened);
    fileOpen_ = true;
    filePath_ = fullPath;
    filePosition_ = 0;
    fileSize_ = fsize;
    printStats_->setCurrentFile(filename);
}

void VirtualSdcard::resetFile(GcodeCommand* gcmd)
{
    (void)gcmd;
    if (fileOpen_) {
        // M23/SDCARD_PRINT_FILE reach here only after the isActive()
        // busy check, so upstream's do_pause() inside _reset_file is a
        // no-op; the flag+epoch path stays as defense in depth.
        doPause();
        workEpoch_++;
        closeFile();
    }
    resetFileTail();
}

Task<void> VirtualSdcard::resetFileTask()
{
    if (fileOpen_) {
        // SDCARD_RESET_FILE has no busy check upstream — _reset_file's
        // do_pause() genuinely waits for the work handler to exit.
        co_await pauseTask();
        closeFile();
    }
    resetFileTail();
    co_return;
}

void VirtualSdcard::resetFileTail()
{
    // Upstream _reset_file tail: file_position/file_size only —
    // next_file_position is left untouched upstream as well.
    filePosition_ = fileSize_ = 0;
    printStats_->reset();
    printer_->sendEvent("virtual_sdcard:reset_file");
}

void VirtualSdcard::closeFile()
{
    if (file_.is_open())
        file_.close();
    fileOpen_ = false;
    filePath_.clear();
}

// -- G-code commands ----------------------------------------------------------

void VirtualSdcard::cmdError(GcodeCommand& gcmd)
{
    (void)gcmd;
    throw CommandError("SD write not supported");
}

void VirtualSdcard::cmdM20(GcodeCommand& gcmd)
{
    auto files = getFileList(/*checkSubdirs=*/false, &gcmd);
    gcmd.responder()->respondRaw("Begin file list");
    for (const auto& [fname, fsize] : files)
        gcmd.responder()->respondRaw(
            std::format("{} {}", fname, fsize));
    gcmd.responder()->respondRaw("End file list");
}

void VirtualSdcard::cmdM21(GcodeCommand& gcmd)
{
    (void)gcmd;
    gcmd.responder()->respondRaw("SD card ok");
}

void VirtualSdcard::cmdM23(GcodeCommand& gcmd)
{
    if (isActive())
        throw CommandError("SD busy");
    resetFile(&gcmd);
    std::string filename = gcmd.rawParams();
    // upstream .strip() then strip one leading '/'
    const auto first = filename.find_first_not_of(" \t\r\n");
    const auto last = filename.find_last_not_of(" \t\r\n");
    filename = first == std::string::npos
                   ? std::string()
                   : filename.substr(first, last - first + 1);
    if (!filename.empty() && filename.front() == '/')
        filename.erase(filename.begin());
    loadFile(gcmd, filename, /*checkSubdirs=*/false);
}

void VirtualSdcard::cmdM24(GcodeCommand& gcmd)
{
    (void)gcmd;
    doResume();
}

Task<void> VirtualSdcard::cmdM25Task(GcodeCommand& gcmd)
{
    (void)gcmd;
    co_await pauseTask();
    co_return;
}

void VirtualSdcard::cmdM26(GcodeCommand& gcmd)
{
    if (isActive())
        throw CommandError("SD busy");
    // Upstream gcmd.get_int('S', minval=0): S is required.
    if (gcmd.params().find("S") == nullptr)
        gcmd.getInt("S"); // throws "missing S"
    const int64_t pos = gcmd.getInt("S", 0, 0, std::nullopt);
    filePosition_ = static_cast<uint64_t>(pos);
}

void VirtualSdcard::cmdM27(GcodeCommand& gcmd)
{
    if (!fileOpen_) {
        gcmd.responder()->respondRaw("Not SD printing.");
        return;
    }
    gcmd.responder()->respondRaw(
        std::format("SD printing byte {}/{}", filePosition_, fileSize_));
}

Task<void> VirtualSdcard::cmdSdcardResetFileTask(GcodeCommand& gcmd)
{
    if (cmdFromSd_)
        throw CommandError(
            "SDCARD_RESET_FILE cannot be run from the sdcard");
    co_await resetFileTask();
    co_return;
}

void VirtualSdcard::cmdSdcardPrintFile(GcodeCommand& gcmd)
{
    if (isActive())
        throw CommandError("SD busy");
    resetFile(&gcmd);
    std::string filename = gcmd.get("FILENAME");
    if (!filename.empty() && filename.front() == '/')
        filename.erase(filename.begin());
    loadFile(gcmd, filename, /*checkSubdirs=*/true);
    doResume();
}

// -- Pause / resume / cancel ---------------------------------------------------

void VirtualSdcard::doPause()
{
    if (workActive_) {
        mustPauseWork_ = true;
        // Upstream busy-waits for the work handler to exit; our handler
        // exits on its next yield (single-threaded reactor — it cannot be
        // mid-dispatch while this handler runs).
    }
}

Task<void> VirtualSdcard::pauseTask()
{
    // Upstream do_pause(): no-op when the work timer is gone; the flag
    // is still set first so a not-yet-dispatched handler exits at its
    // first loop check (upstream registers work_timer at do_resume).
    if (!isActive())
        co_return;
    mustPauseWork_ = true;
    if (cmdFromSd_)
        co_return; // upstream `not cmd_from_sd` wait escape
    auto done = std::make_shared<Completion<void>>(printer_->reactor());
    pauseWaiters_.push_back(done);
    co_await *done;
    co_return;
}

void VirtualSdcard::signalPauseWaiters()
{
    auto waiters = std::move(pauseWaiters_);
    pauseWaiters_.clear();
    for (auto& w : waiters)
        w->complete();
}

void VirtualSdcard::doResume()
{
    if (isActive())
        throw CommandError("SD busy");
    mustPauseWork_ = false;
    workTask_ = workHandler();
}

Task<void> VirtualSdcard::cancelTask()
{
    if (fileOpen_) {
        if (isActive()) {
            // Upstream do_cancel -> do_pause(): waits for the work
            // handler to exit.  Its tail runs note_pause while the file
            // is still open — preserving upstream's
            // note_pause -> note_cancel ordering with no epoch hack.
            co_await pauseTask();
            // When pauseTask() returned via the cmd_from_sd escape the
            // handler is still live; leaving the epoch untouched lets
            // its tail record note_complete after our note_cancel —
            // the upstream quirk.  Otherwise the tail already ran
            // note_pause, preserving upstream ordering with no epoch
            // hack needed.
        }
        closeFile();
        printStats_->noteCancel();
    }
    filePosition_ = fileSize_ = 0;
    co_return;
}

// -- Events / stats ------------------------------------------------------------

void VirtualSdcard::handleAnalyzeShutdown(const EventArgs& /*args*/)
{
    if (!isActive())
        return;
    const uint64_t filePosition = filePosition_;
    // Upstream schedules log_debug_data on the reactor: dump the g-code
    // around the current position for post-mortem analysis.
    printer_->reactor().registerCallback(
        [this, filePosition](double) {
            try {
                if (!file_.is_open())
                    return;
                const uint64_t readpos = filePosition > 1024
                                             ? filePosition - 1024
                                             : 0;
                const uint64_t readcount = filePosition - readpos;
                file_.clear();
                file_.seekg(static_cast<std::streamoff>(readpos));
                std::string data(static_cast<size_t>(readcount) + 128, '\0');
                file_.read(data.data(),
                           static_cast<std::streamsize>(data.size()));
                data.resize(static_cast<size_t>(file_.gcount()));
                const std::string upcoming =
                    data.substr(static_cast<size_t>(std::min<uint64_t>(
                        readcount, data.size())));
                printer_->log(std::format(
                    "Virtual sdcard ({}): {}\nUpcoming ({}): {}",
                    readpos, data.substr(0, static_cast<size_t>(
                                             std::min<uint64_t>(
                                                 readcount, data.size()))),
                    filePosition, upcoming));
            } catch (...) {
                printer_->log("virtual_sdcard shutdown read");
            }
        });
    mustPauseWork_ = true;
}

StatusValue VirtualSdcard::handleDebuginputExit(const EventArgs& /*args*/)
{
    // When in batch debugging mode, wait until sdcard idle before exiting.
    return statusBool(!isActive());
}

StatusMap VirtualSdcard::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["file_path"] =
        fileOpen_ ? statusString(filePath_) : statusNull();
    const double progress =
        fileSize_ ? static_cast<double>(filePosition_) /
                        static_cast<double>(fileSize_)
                  : 0.;
    out.items["progress"] = statusDouble(progress);
    out.items["is_active"] = statusBool(isActive());
    out.items["file_position"] = statusInt(
        static_cast<int64_t>(filePosition_));
    out.items["file_size"] = statusInt(static_cast<int64_t>(fileSize_));
    return out;
}

std::pair<bool, std::string>
VirtualSdcard::stats(double /*eventtime*/)
{
    if (!isActive())
        return {false, ""};
    return {true, std::format("sd_pos={}", filePosition_)};
}

// -- Background work ------------------------------------------------------------

bool VirtualSdcard::readChunk(std::deque<std::string>& lines,
                              std::string& partial)
{
    // Bounded 8 KiB reads — same chunk size as upstream.
    char buf[8192];
    file_.read(buf, sizeof(buf));
    const std::streamsize n = file_.gcount();
    if (n <= 0)
        return false;

    const std::string data(buf, static_cast<size_t>(n));
    std::vector<std::string> pieces;
    size_t start = 0;
    while (true) {
        const size_t nl = data.find('\n', start);
        if (nl == std::string::npos) {
            pieces.push_back(data.substr(start));
            break;
        }
        pieces.push_back(data.substr(start, nl - start));
        start = nl + 1;
    }
    // Upstream: lines[0] = partial_input + lines[0];
    //          partial_input = lines.pop()
    if (!pieces.empty()) {
        pieces.front() = partial + pieces.front();
        partial = pieces.back();
        pieces.pop_back();
    }
    for (auto& piece : pieces)
        lines.push_back(std::move(piece));
    return true;
}

Task<void> VirtualSdcard::workHandler()
{
    const uint64_t epoch = workEpoch_;
    workActive_ = true;
    Reactor& reactor = printer_->reactor();

    // Upstream: current_file.seek(self.file_position) at handler start.
    if (!fileOpen_) {
        // M24 with no file loaded — upstream logs the seek failure.
        printer_->log("virtual_sdcard seek");
        workActive_ = false;
        signalPauseWaiters();
        co_return;
    }
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(filePosition_));
    if (!file_) {
        printer_->log("virtual_sdcard seek");
        workActive_ = false;
        signalPauseWaiters();
        co_return;
    }

    printStats_->noteStart();

    std::deque<std::string> lines;
    std::string partialInput;
    std::string errorMessage;
    bool dispatchError = false;

    auto& gcodeMutex = gcode_->getMutex();

    while (!mustPauseWork_) {
        if (lines.empty()) {
            // Read more data (bounded chunk; synchronous local I/O).
            if (!readChunk(lines, partialInput)) {
                if (file_.bad()) {
                    // Upstream read() exception -> break (note_pause
                    // path since current_file stays open).
                    break;
                }
                // End of file
                closeFile();
                gcode_->respondRaw("Done printing file");
                break;
            }
            // Upstream reactor.pause(NOW): yield one reactor turn per
            // chunk so pause/cancel can interleave.
            co_await yieldOnce(reactor);
            continue;
        }
        // Pause if any other request is pending in the gcode class
        // (upstream gcode_mutex.test() + reactor.pause(+0.050) retry).
        if (gcodeMutex.test()) {
            co_await sleepUntil(reactor, reactor.monotonic() + 0.050);
            continue;
        }
        // Dispatch command
        const std::string line = std::move(lines.front());
        lines.pop_front();
        cmdFromSd_ = true;
        const uint64_t computedNext =
            filePosition_ + line.size() + 1;
        nextFilePosition_ = computedNext;
        dispatchError = false;
        try {
            co_await gcode_->runScript(line);
        } catch (const CommandError& e) {
            // Upstream: error_message = str(e); run on_error_gcode;
            // break — before file_position is updated and while
            // cmd_from_sd is still set.
            errorMessage = e.what();
            dispatchError = true;
        } catch (...) {
            printer_->log("virtual_sdcard dispatch");
            break;
        }
        if (dispatchError) {
            // co_await is not permitted inside a catch handler, so the
            // on_error_gcode dispatch happens here (still "from sd").
            try {
                auto rendered = gcodeMacro_->renderMacroTemplate(
                    onErrorTemplate_, {}, ParamMap{}, "");
                if (rendered)
                    co_await gcode_->runScript(*rendered);
            } catch (...) {
                printer_->log("virtual_sdcard on_error");
            }
            break;
        }
        cmdFromSd_ = false;
        filePosition_ = nextFilePosition_;
        // Do we need to skip around?  (set_file_position during dispatch)
        if (nextFilePosition_ != computedNext) {
            file_.clear();
            file_.seekg(static_cast<std::streamoff>(filePosition_));
            if (!file_) {
                workActive_ = false;
                cmdFromSd_ = false;
                signalPauseWaiters();
                co_return;
            }
            lines.clear();
            partialInput.clear();
        }
    }

    workActive_ = false;
    cmdFromSd_ = false;
    if (epoch == workEpoch_) {
        if (dispatchError) {
            printStats_->noteError(errorMessage);
        } else if (fileOpen_) {
            printStats_->notePause();
        } else {
            printStats_->noteComplete();
        }
    }
    signalPauseWaiters();
    co_return;
}

void registerVirtualSdcardModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "virtual_sdcard", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<VirtualSdcard>(config);
        });
}

} // namespace tether::klipper::host
