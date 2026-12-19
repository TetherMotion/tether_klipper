/**
 * @file test_klipper_master_sdcard.cpp
 * @brief Tests for master virtual_sdcard + pause_resume + print_stats:
 * cooperative pause/cancel semantics matching upstream's blocking
 * do_pause()/do_cancel() busy-wait (KLIPPY R8).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/AioExecutor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PauseResume.hpp"
#include "tether/klipper/host/PrintStats.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"
#include "tether/klipper/host/Webhooks.hpp"

#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace tether::klipper::host {
namespace {

/// Advance the reactor's monotonic clock, dispatching timers and
/// resuming suspended command/work coroutines.
void pump(Reactor& reactor, double seconds = 0.05)
{
    reactor.pause(reactor.monotonic() + seconds);
}

struct Fixture {
    Fixture() : args{}, printer(reactor, args)
    {
        sdDir_ = std::filesystem::temp_directory_path() /
                 ("tether_sd_" + std::to_string(::getpid()));
        std::filesystem::create_directories(sdDir_);

        addEarlyPrinterObjects(printer);
        addEarlyPrinterObjectsWebhooks(printer);
        auto& reg = printer.moduleRegistry();
        registerGcodeMoveModule(reg);
        registerGcodeMacroModule(reg);
        registerAioExecutorModule(reg);
        registerPrintStatsModule(reg);
        registerVirtualSdcardModule(reg);
        registerPauseResumeModule(reg);
        gcode = dynamic_cast<GcodeDispatch*>(
            printer.lookupObject("gcode", nullptr).get());
        if (!gcode)
            throw std::runtime_error("gcode object missing");
        gcode->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });
        gcode->registerCommand(
            "TESTLINE",
            [this](GcodeCommand&) { ++sdLines_; }, true);
        // GATEWAIT suspends until the test releases gate_ — stands in
        // for M400/heater-wait/macro commands that yield mid-dispatch.
        gcode->registerAsyncCommand(
            "GATEWAIT",
            [this](GcodeCommand&) -> Task<void> {
                gateEntered_ = true;
                co_await *gate_;
                co_return;
            },
            true);

        const std::string cfg =
            "[gcode_move]\n[gcode_macro]\n[aio_executor]\n"
            "[print_stats]\n[virtual_sdcard]\npath = " + sdDir_.string() +
            "\n[pause_resume]\n";
        ConfigFile fc = ConfigFileReader::buildFileconfig(cfg, "test");
        auto tracking = std::make_shared<ConfigAccessTracking>();
        ConfigWrapper root(&printer, &fc, tracking, "printer");
        for (const char* s :
             {"gcode_move", "gcode_macro", "aio_executor", "print_stats",
              "virtual_sdcard", "pause_resume"})
        {
            printer.loadObject(root, s);
        }
        gate_.emplace(reactor);
        printer.sendEventWhile("klippy:connect", [] { return true; });
        // GCodeMove::handleReady requires a 'toolhead' object this
        // fixture deliberately does not build (no MCU/kinematics); the
        // gcode ready flag is set by the earlier-registered gcode
        // handler, so swallowing the throw leaves SD commands usable.
        try {
            printer.sendEventWhile("klippy:ready", [] { return true; });
        } catch (const std::exception&) {
        }

        vSd = dynamic_cast<VirtualSdcard*>(
            printer.lookupObject("virtual_sdcard", nullptr).get());
        pauseResume = dynamic_cast<PauseResume*>(
            printer.lookupObject("pause_resume", nullptr).get());
        webhooks = dynamic_cast<Webhooks*>(
            printer.lookupObject("webhooks", nullptr).get());
        stats = dynamic_cast<PrintStats*>(
            printer.lookupObject("print_stats", nullptr).get());
        if (!vSd || !pauseResume || !stats || !webhooks)
            throw std::runtime_error("sd/pause/stats objects missing");
    }

    ~Fixture()
    {
        std::error_code ec;
        std::filesystem::remove_all(sdDir_, ec);
    }

    void writeSdFile(const std::string& name, const std::string& body)
    {
        std::ofstream f(sdDir_ / name, std::ios::binary);
        f << body;
    }

    std::string statsField(const char* key) const
    {
        auto m = stats->getStatus(0.0);
        const auto it = m.items.find(key);
        if (it == m.items.end())
            return "";
        if (const auto* s = std::get_if<std::string>(&it->second.data))
            return *s;
        return "";
    }
    std::string statsState() const { return statsField("state"); }
    std::string statsMessage() const { return statsField("message"); }

    Reactor reactor;
    StartArgs args;
    Printer printer;
    GcodeDispatch* gcode = nullptr;
    VirtualSdcard* vSd = nullptr;
    PauseResume* pauseResume = nullptr;
    Webhooks* webhooks = nullptr;
    PrintStats* stats = nullptr;
    std::filesystem::path sdDir_;
    std::vector<std::string> out;
    int sdLines_ = 0;
    std::optional<Completion<void>> gate_;
    bool gateEntered_ = false;
};

/// Upstream cmd_M25 blocks in do_pause() until the work handler exits;
/// the async port suspends the command batch the same way — the "ok"
/// ack and any following commands in the batch must not appear until
/// the handler has actually stopped.
TEST(SdcardPause, M25WaitsForWorkHandlerExit)
{
    Fixture f;
    f.writeSdFile("pause.gcode",
                  "TESTLINE\nTESTLINE\nTESTLINE\nTESTLINE\n");
    f.gcode->processCommands({"M23 pause.gcode"});
    f.gcode->processCommands({"M24"});
    ASSERT_TRUE(f.vSd->isActive());

    f.out.clear();
    f.gcode->processCommands({"M25", "TESTLINE"});

    // The batch is suspended inside M25's do_pause wait: no acks yet and
    // the work handler has not been released.
    EXPECT_TRUE(f.out.empty());
    EXPECT_TRUE(f.vSd->isActive());

    pump(f.reactor);

    // Handler exited (note_pause recorded while file was open), then the
    // batch resumed in order.
    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "paused");
    ASSERT_EQ(f.out.size(), 2u);
    EXPECT_EQ(f.out[0], "ok"); // M25
    EXPECT_EQ(f.out[1], "ok"); // TESTLINE
}

/// PAUSE goes through send_pause_command -> do_pause upstream; the async
/// port must suspend until the sd work handler exits before running
/// SAVE_GCODE_STATE and setting is_paused.
TEST(SdcardPause, PauseCommandSuspendsUntilHandlerExits)
{
    Fixture f;
    f.writeSdFile("p.gcode", "TESTLINE\nTESTLINE\nTESTLINE\n");
    f.gcode->processCommands({"M23 p.gcode"});
    f.gcode->processCommands({"M24"});
    ASSERT_TRUE(f.vSd->isActive());

    f.out.clear();
    f.gcode->processCommands({"PAUSE"});

    // Still suspended: not paused yet, sd still streaming.
    EXPECT_FALSE(f.pauseResume->isPaused());
    EXPECT_TRUE(f.vSd->isActive());

    pump(f.reactor);

    EXPECT_TRUE(f.pauseResume->isPaused()) << f.statsMessage();
    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "paused") << f.statsMessage();
    ASSERT_FALSE(f.out.empty());
    EXPECT_EQ(f.out.back(), "ok");
}

/// M24 after PAUSE restarts the work handler (upstream do_resume) and
/// the print runs to completion -> print_stats "complete".  (The full
/// RESUME command additionally runs RESTORE_GCODE_STATE MOVE=1 which
/// requires a toolhead — covered by the E2E fixtures.)
TEST(SdcardPause, ResumeRestartsStreamingToCompletion)
{
    Fixture f;
    f.writeSdFile("r.gcode", "TESTLINE\nTESTLINE\n");
    f.gcode->processCommands({"M23 r.gcode"});
    f.gcode->processCommands({"M24"});
    f.gcode->processCommands({"PAUSE"});
    pump(f.reactor);
    ASSERT_TRUE(f.pauseResume->isPaused());
    ASSERT_EQ(f.statsState(), "paused");

    f.out.clear();
    f.gcode->processCommands({"M24"});
    // do_resume is non-blocking upstream — handler restarts immediately.
    EXPECT_TRUE(f.vSd->isActive());

    for (int i = 0; i < 20 && f.vSd->isActive(); ++i)
        pump(f.reactor);

    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "complete");
}

/// CANCEL_PRINT -> do_cancel waits for the handler, closes the file and
/// records note_cancel (final print_stats state "cancelled").
TEST(SdcardPause, CancelPrintAwaitsHandlerAndNotesCancel)
{
    Fixture f;
    f.writeSdFile("c.gcode", "TESTLINE\nTESTLINE\nTESTLINE\n");
    f.gcode->processCommands({"M23 c.gcode"});
    f.gcode->processCommands({"M24"});
    ASSERT_TRUE(f.vSd->isActive());

    f.out.clear();
    f.gcode->processCommands({"CANCEL_PRINT"});
    EXPECT_TRUE(f.vSd->isActive()); // still waiting for handler exit

    pump(f.reactor);

    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "cancelled");
    // File closed: M27 reports not printing and file_path is null.
    f.out.clear();
    f.gcode->processCommands({"M27"});
    EXPECT_TRUE(std::any_of(
        f.out.begin(), f.out.end(),
        [](const std::string& m) {
            return m.find("Not SD printing") != std::string::npos;
        }));
}

/// A PAUSE line inside the sd file itself exercises upstream's
/// `cmd_from_sd` deadlock escape: do_pause sets the flag but does not
/// wait, so the handler can exit on its own.  Without the escape the
/// command would deadlock — the test completing at all proves it.
TEST(SdcardPause, PauseInsideSdFileDoesNotDeadlock)
{
    Fixture f;
    f.writeSdFile("selfpause.gcode",
                  "TESTLINE\nPAUSE\nTESTLINE\n");
    f.gcode->processCommands({"M23 selfpause.gcode"});
    f.gcode->processCommands({"M24"});

    for (int i = 0; i < 50 && f.vSd->isActive(); ++i)
        pump(f.reactor, 0.02);

    EXPECT_TRUE(f.pauseResume->isPaused()) << f.statsMessage();
    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "paused") << f.statsMessage();
    // Only the line before PAUSE was dispatched — the handler exited
    // at the loop check once must_pause_work was set.
    EXPECT_EQ(f.sdLines_, 1);
}

/// SDCARD_RESET_FILE has no busy check upstream — its _reset_file ->
/// do_pause genuinely waits for an active print to stop.
TEST(SdcardPause, SdcardResetFileWaitsForActivePrint)
{
    Fixture f;
    f.writeSdFile("reset.gcode", "TESTLINE\nTESTLINE\nTESTLINE\n");
    f.gcode->processCommands({"M23 reset.gcode"});
    f.gcode->processCommands({"M24"});
    ASSERT_TRUE(f.vSd->isActive());

    f.out.clear();
    f.gcode->processCommands({"SDCARD_RESET_FILE"});
    EXPECT_TRUE(f.vSd->isActive()); // suspended in do_pause wait

    pump(f.reactor);

    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "standby"); // print_stats.reset()
}

/// Pause while the SD handler is suspended inside a yielding command
/// (M400/heater-wait/macro stand-in).  Upstream do_pause's wait exits
/// as soon as cmd_from_sd is true — which covers the whole run_script
/// dispatch — so PAUSE completes immediately (is_paused set,
/// SAVE_GCODE_STATE run) while the handler is still parked; the handler
/// itself exits at its loop check once the command finishes.
TEST(SdcardPause, PauseDuringSuspendedSdCommand)
{
    Fixture f;
    f.writeSdFile("gate.gcode", "GATEWAIT\nTESTLINE\n");
    f.gcode->processCommands({"M23 gate.gcode"});
    f.gcode->processCommands({"M24"});

    // Pump until the handler is parked inside GATEWAIT.
    for (int i = 0; i < 50 && !f.gateEntered_; ++i)
        pump(f.reactor, 0.02);
    ASSERT_TRUE(f.gateEntered_);
    ASSERT_TRUE(f.vSd->isActive());

    f.out.clear();
    f.gcode->processCommands({"PAUSE"});
    pump(f.reactor, 0.05);

    // cmd_from_sd escape: PAUSE completed during the suspension —
    // is_paused is set but the handler has NOT exited yet (upstream:
    // work_timer still registered, print_stats still "printing").
    EXPECT_TRUE(f.pauseResume->isPaused());
    EXPECT_TRUE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "printing");

    // Release the command: handler finishes the line, sees
    // must_pause_work at the loop check, exits -> note_pause.
    f.gate_->complete();
    for (int i = 0; i < 50 && f.vSd->isActive(); ++i)
        pump(f.reactor, 0.02);

    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "paused");
    // The TESTLINE after GATEWAIT was never dispatched.
    EXPECT_EQ(f.sdLines_, 0);
}

/// Upstream pause_resume.py registers pause_resume/{pause,resume,cancel}
/// webhooks endpoints; the master port registers all three.
TEST(PauseResumeEndpoints, EndpointsRegistered)
{
    Fixture f;
    const auto names = f.webhooks->endpointNames();
    for (const char* p : {"pause_resume/pause", "pause_resume/resume",
                          "pause_resume/cancel"})
        EXPECT_NE(std::find(names.begin(), names.end(), p), names.end())
            << p;
    // Unknown paths still raise WebRequestError.
    EXPECT_THROW(f.webhooks->getCallback("pause_resume/bogus"),
                 WebRequestError);
}

/// Upstream _handle_pause_request runs gcode.run_script("PAUSE").
/// Without an active print PAUSE records "action:paused" and sets the
/// paused flag (no SD handler to wait for).
TEST(PauseResumeEndpoints, PauseRunsPauseScript)
{
    Fixture f;
    ASSERT_FALSE(f.pauseResume->isPaused());
    f.out.clear();

    auto resp = f.webhooks->handleRequest(
        nullptr, "pause_resume/pause", {}, StatusValue{int64_t{1}});
    pump(f.reactor);

    ASSERT_TRUE(resp.has_value());
    EXPECT_TRUE(resp->items.count("result")) << "endpoint returned an error";
    EXPECT_TRUE(f.pauseResume->isPaused());
    EXPECT_TRUE(std::any_of(
        f.out.begin(), f.out.end(),
        [](const std::string& m) {
            return m.find("action:paused") != std::string::npos;
        })) << "PAUSE script did not run";
}

/// Upstream _handle_resume_request runs gcode.run_script("RESUME").
/// With no paused print RESUME responds "Print is not paused, resume
/// aborted" — proof the script reached the command handler.
TEST(PauseResumeEndpoints, ResumeRunsResumeScript)
{
    Fixture f;
    ASSERT_FALSE(f.pauseResume->isPaused());
    f.out.clear();

    f.webhooks->handleRequest(nullptr, "pause_resume/resume", {},
                              StatusValue{int64_t{1}});
    pump(f.reactor);

    EXPECT_FALSE(f.pauseResume->isPaused());
    EXPECT_TRUE(std::any_of(
        f.out.begin(), f.out.end(),
        [](const std::string& m) {
            return m.find("resume aborted") != std::string::npos;
        })) << "RESUME script did not run";
}

/// Upstream _handle_cancel_request runs gcode.run_script("CANCEL_PRINT").
/// During an active print that is the full do_cancel path: the handler
/// stops and print_stats records "cancelled".
TEST(PauseResumeEndpoints, CancelRunsCancelPrintScript)
{
    Fixture f;
    f.writeSdFile("ep.gcode", "TESTLINE\nTESTLINE\nTESTLINE\n");
    f.gcode->processCommands({"M23 ep.gcode"});
    f.gcode->processCommands({"M24"});
    ASSERT_TRUE(f.vSd->isActive());

    f.webhooks->handleRequest(nullptr, "pause_resume/cancel", {},
                              StatusValue{int64_t{1}});
    pump(f.reactor);

    EXPECT_FALSE(f.vSd->isActive());
    EXPECT_EQ(f.statsState(), "cancelled");
}

/// A webhooks endpoint running gcode must serialize with commands
/// already in flight: the endpoint's run_script takes the gcode mutex,
/// so a PAUSE issued mid-print pauses only after the current line.
TEST(PauseResumeEndpoints, EndpointScriptRunsUnderGcodeMutex)
{
    Fixture f;
    f.writeSdFile("mx.gcode", "GATEWAIT\nTESTLINE\n");
    f.gcode->processCommands({"M23 mx.gcode"});
    f.gcode->processCommands({"M24"});
    for (int i = 0; i < 50 && !f.gateEntered_; ++i)
        pump(f.reactor, 0.02);
    ASSERT_TRUE(f.gateEntered_);

    f.webhooks->handleRequest(nullptr, "pause_resume/pause", {},
                              StatusValue{int64_t{1}});
    pump(f.reactor, 0.05);

    // The script is queued behind the in-flight GATEWAIT: nothing ran.
    EXPECT_FALSE(f.pauseResume->isPaused());

    f.gate_->complete();
    for (int i = 0; i < 50 && !f.pauseResume->isPaused(); ++i)
        pump(f.reactor, 0.02);
    EXPECT_TRUE(f.pauseResume->isPaused()) << f.statsMessage();
}

} // namespace
} // namespace tether::klipper::host
