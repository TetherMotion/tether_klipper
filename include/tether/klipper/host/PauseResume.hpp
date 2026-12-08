#pragma once

/**
 * @file PauseResume.hpp
 * @brief Host2 pause_resume — port of klippy/extras/pause_resume.py
 * (KLIPPY-037): PAUSE / RESUME / CANCEL_PRINT / CLEAR_PAUSE commands and
 * the pause_resume state machine.
 *
 * Upstream also registers webhooks endpoints
 * (pause_resume/{pause,resume,cancel}); the host2 HTTP layer does not yet
 * expose a webhooks printer object, so only the g-code commands and
 * events are ported (deviation noted in KLIPPY-037 report).
 */

#include <string>

#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeCommand;
class GcodeDispatch;
class ModuleRegistry;
class Printer;
class VirtualSdcard;

/// Upstream pause_resume.PauseResume — 'pause_resume' printer object.
class PauseResume : public PrinterObject {
public:
    explicit PauseResume(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream is_paused / pause_command_sent state (tests).
    bool isPaused() const { return isPaused_; }

    /**
     * @brief Upstream send_pause_command / send_resume_command — public
     * in C++ because filament sensors and palette2 invoke them from
     * event/timer callbacks exactly like upstream modules do.
     */
    void sendPauseCommand();
    void sendResumeCommand();

private:
    void handleConnect();
    bool isSdActive() const;
    void clearPause(GcodeCommand& gcmd);

    void cmdPause(GcodeCommand& gcmd);
    void cmdResume(GcodeCommand& gcmd);
    void cmdClearPause(GcodeCommand& gcmd);
    void cmdCancelPrint(GcodeCommand& gcmd);

    GcodeDispatch* gcode_ = nullptr;
    Printer* printer_ = nullptr;
    double recoverVelocity_ = 50.;

    VirtualSdcard* vSd_ = nullptr;
    bool isPaused_ = false;
    bool sdPaused_ = false;
    bool pauseCommandSent_ = false;
};

/// Register the 'pause_resume' module (load_config singleton).
void registerPauseResumeModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
