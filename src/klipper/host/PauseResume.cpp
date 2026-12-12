#include "tether/klipper/host/PauseResume.hpp"

#include <format>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"
#include "tether/klipper/host/Webhooks.hpp"

namespace tether::klipper::host {

namespace {

/// Fire-and-forget gcode.run_script (upstream run_script call sites).
Task<void> spawnRunScript(GcodeDispatch* gcode, std::string script)
{
    co_await gcode->runScript(script);
}

void spawnScript(GcodeDispatch* gcode, const std::string& script)
{
    auto task = spawnRunScript(gcode, script);
    task.detach();
}

} // namespace

PauseResume::PauseResume(ConfigWrapper& config)
    : PrinterObject(config.getPrinter())
{
    printer_ = config.getPrinter();
    gcode_ = dynamic_cast<GcodeDispatch*>(
        printer_->lookupObject("gcode", nullptr).get());
    if (!gcode_)
        throw ConfigError("pause_resume requires the 'gcode' object");

    // Upstream: self.recover_velocity = config.getfloat('recover_velocity', 50.)
    recoverVelocity_ =
        config.getFloatOr("recover_velocity", 50.0).value_or(50.0);

    // Upstream: v_sd resolved lazily on klippy:connect.
    printer_->registerEventHandler(
        "klippy:connect",
        [this](const EventArgs&) -> StatusValue {
            handleConnect();
            return statusNull();
        });

    gcode_->registerAsyncCommand(
        "PAUSE",
        [this](GcodeCommand& g) -> Task<void> { return cmdPauseTask(g); },
        false, "Pauses the current print");
    gcode_->registerCommand(
        "RESUME", [this](GcodeCommand& g) { cmdResume(g); }, false,
        "Resumes the print from a pause");
    gcode_->registerCommand(
        "CLEAR_PAUSE", [this](GcodeCommand& g) { cmdClearPause(g); }, false,
        "Clears the current paused state without resuming the print");
    gcode_->registerAsyncCommand(
        "CANCEL_PRINT",
        [this](GcodeCommand& g) -> Task<void> { return cmdCancelPrintTask(g); },
        false, "Cancel the current print");

    // Upstream registers webhooks endpoints pause_resume/{pause,resume,
    // cancel}; each runs the corresponding gcode script.
    auto whObj = printer_->lookupObject("webhooks", nullptr);
    auto* wh = dynamic_cast<Webhooks*>(whObj.get());
    if (!wh)
        throw ConfigError(
            "pause_resume requires a 'webhooks' printer object");
    wh->registerEndpoint("pause_resume/pause", [this](WebRequest&) {
        spawnScript(gcode_, "PAUSE");
    });
    wh->registerEndpoint("pause_resume/resume", [this](WebRequest&) {
        spawnScript(gcode_, "RESUME");
    });
    wh->registerEndpoint("pause_resume/cancel", [this](WebRequest&) {
        spawnScript(gcode_, "CANCEL_PRINT");
    });
}

void PauseResume::handleConnect()
{
    auto obj = printer_->lookupObject("virtual_sdcard", nullptr);
    vSd_ = dynamic_cast<VirtualSdcard*>(obj.get());
}

StatusMap PauseResume::getStatus(double /*eventtime*/)
{
    StatusMap out;
    out.items["is_paused"] = statusBool(isPaused_);
    return out;
}

bool PauseResume::isSdActive() const
{
    return vSd_ != nullptr && vSd_->isActive();
}

void PauseResume::sendPauseCommand()
{
    // This sends the appropriate pause command from an event.  Note the
    // difference between pause_command_sent and is_paused, the module
    // isn't officially paused until the PAUSE gcode executes.
    if (!pauseCommandSent_) {
        if (isSdActive()) {
            // Printing from virtual sd, run pause command
            sdPaused_ = true;
            vSd_->doPause();
        } else {
            sdPaused_ = false;
            gcode_->respondInfo("action:paused");
        }
        pauseCommandSent_ = true;
    }
}

Task<void> PauseResume::sendPauseCommandTask()
{
    // Async twin of sendPauseCommand(): upstream's do_pause() busy-wait
    // becomes a cooperative suspend on the work handler's exit.
    if (!pauseCommandSent_) {
        if (isSdActive()) {
            sdPaused_ = true;
            co_await vSd_->pauseTask();
        } else {
            sdPaused_ = false;
            gcode_->respondInfo("action:paused");
        }
        pauseCommandSent_ = true;
    }
    co_return;
}

Task<void> PauseResume::cmdPauseTask(GcodeCommand& gcmd)
{
    if (isPaused_) {
        gcmd.responder()->respondInfo("Print already paused");
        co_return;
    }
    co_await sendPauseCommandTask();
    gcode_->runScriptFromCommand("SAVE_GCODE_STATE NAME=PAUSE_STATE");
    isPaused_ = true;
    co_return;
}

void PauseResume::sendResumeCommand()
{
    if (sdPaused_) {
        // Printing from virtual sd, run resume command
        vSd_->doResume();
        sdPaused_ = false;
    } else {
        gcode_->respondInfo("action:resumed");
    }
    pauseCommandSent_ = false;
}

void PauseResume::cmdResume(GcodeCommand& gcmd)
{
    if (!isPaused_) {
        gcmd.responder()->respondInfo(
            "Print is not paused, resume aborted");
        return;
    }
    const double velocity =
        gcmd.getFloat("VELOCITY", recoverVelocity_);
    gcode_->runScriptFromCommand(
        std::format(
            "RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=1 "
            "MOVE_SPEED={:.4f}",
            velocity));
    sendResumeCommand();
    isPaused_ = false;
}

void PauseResume::clearPause(GcodeCommand& /*gcmd*/)
{
    isPaused_ = pauseCommandSent_ = false;
}

void PauseResume::cmdClearPause(GcodeCommand& gcmd)
{
    clearPause(gcmd);
}

Task<void> PauseResume::cmdCancelPrintTask(GcodeCommand& gcmd)
{
    if (isSdActive() || sdPaused_) {
        co_await vSd_->cancelTask();
    } else {
        gcmd.responder()->respondInfo("action:cancel");
    }
    clearPause(gcmd);
    co_return;
}

void registerPauseResumeModule(ModuleRegistry& registry)
{
    registry.registerModule(
        "pause_resume", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PauseResume>(config);
        });
}

} // namespace tether::klipper::host
