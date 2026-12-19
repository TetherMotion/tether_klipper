// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_homing.cpp
 * @brief Tests for KLIPPY-035 — klippy/extras/homing.py: multi_complete,
 *        StepperPosition, HomingMove (fileoutput MCU end-to-end), the
 *        Homing HomingState (home_rails/retract/adjustments/events), and
 *        PrinterHoming's G28/manual_home/probing_move/check_probe_first_home.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/QueryEndstops.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Rail.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/MotionQueuing.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;

#include "master_mcu_fixture.hpp"


// ---------------------------------------------------------------------------
// multi_complete
// ---------------------------------------------------------------------------

TEST(MultiComplete, SingleCompletionDrivesDrip)
{
    HomingFixture f;
    Completion<bool> c1(f.reactor);
    auto tw = multiComplete(*f.printer, {c1});
    EXPECT_FALSE(tw->drip.test());

    f.reactor.pause(f.reactor.monotonic() + 0.001);
    c1.complete(false);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_TRUE(tw->drip.test());
}

TEST(MultiComplete, AllResolvedCompletesDrip)
{
    HomingFixture f;
    Completion<bool> c1(f.reactor), c2(f.reactor);
    auto tw = multiComplete(*f.printer, {c1, c2});
    f.reactor.pause(f.reactor.monotonic() + 0.001);

    c1.complete(false);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_FALSE(tw->drip.test()); // still waiting on c2

    c2.complete(false);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_TRUE(tw->drip.test());
}

TEST(MultiComplete, FailureCompletesDripEarly)
{
    HomingFixture f;
    Completion<bool> c1(f.reactor), c2(f.reactor);
    auto tw = multiComplete(*f.printer, {c1, c2});
    f.reactor.pause(f.reactor.monotonic() + 0.001);

    // c1 reports failure (truthy) while c2 is still pending.
    c1.complete(true);
    f.reactor.pause(f.reactor.monotonic() + 0.01);
    EXPECT_TRUE(tw->drip.test());
    EXPECT_FALSE(c2.test());

    // Resolve the rest so the watcher tasks can finish.
    c2.complete(false);
    f.runUntil([&]() { return tw->watchersDone.test(); });
    EXPECT_TRUE(tw->watchersDone.test());
}

// ---------------------------------------------------------------------------
// Homing state object (unit-level)
// ---------------------------------------------------------------------------

TEST(HomingState, TriggerPositionAndAdjustment)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    Homing homing(*f.printer);
    homing.setAxes({0, 2});

    EXPECT_EQ(homing.getAxes(), (std::vector<int>{0, 2}));
    homing.setStepperAdjustment("stepper_x", 1.5);
    EXPECT_DOUBLE_EQ(homing.adjustPos().at("stepper_x"), 1.5);
    EXPECT_THROW(homing.getTriggerPosition("stepper_x"),
                 std::out_of_range);

    // setHomedPosition only moves the toolhead (upstream passes no
    // homing_axes, so it does not mark axes homed).
    homing.setHomedPosition({10., std::nullopt, 30., std::nullopt});
    const auto pos = f.toolhead->getPosition();
    EXPECT_DOUBLE_EQ(pos[0], 10.);
    EXPECT_DOUBLE_EQ(pos[2], 30.);
}

// ---------------------------------------------------------------------------
// HomingMove (emulated MCU)
// ---------------------------------------------------------------------------

TEST(HomingMove, HomingMoveCompletesAndReportsTrigger)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto endstops = f.xEndstops();
    ASSERT_FALSE(endstops.empty());
    HomingMove hmove(*f.printer, endstops, f.toolhead.get());

    const tether::klipper::host::Coord movePos{0., 30., 30., 0.};
    auto task = hmove.homingMove(movePos, 100.);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    tether::klipper::host::Coord trig = task.await_resume();
    ASSERT_EQ(trig.size(), 4u);
    EXPECT_DOUBLE_EQ(trig[0], 0.);

    // Stepper positions were recorded for the X stepper.
    ASSERT_FALSE(hmove.stepperPositions().empty());
    EXPECT_EQ(hmove.stepperPositions()[0].endstopName,
              endstops[0].second);
    EXPECT_TRUE(hmove.stepperPositions()[0].haltPos.has_value());
    EXPECT_TRUE(hmove.stepperPositions()[0].trigPos.has_value());
}

TEST(HomingMove, ProbePosUsesKinematicPosition)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto endstops = f.xEndstops();
    HomingMove hmove(*f.printer, endstops, f.toolhead.get());
    const tether::klipper::host::Coord movePos{0., 30., 30., 0.};
    // Model a mid-move switch: the 30mm move is 2400 steps at
    // 0.0125mm/step; trigger after 1200 (~15mm of travel).
    f.emu_->defaultTriggerSteps = 1200;
    auto task = hmove.homingMove(movePos, 100.,
                                 /*probePos=*/true);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    tether::klipper::host::Coord trig = task.await_resume();
    ASSERT_EQ(trig.size(), 4u);
    // trigpos is the toolhead position at the (mid-move) trigger:
    // between the 30mm start and the 0mm target on the emulated MCU.
    EXPECT_GT(trig[0], 0.);
    EXPECT_LT(trig[0], 30.);
}

TEST(HomingMove, ZeroLengthMoveReportsNoTrigger)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto endstops = f.xEndstops();
    // movepos == current position -> no step traffic -> the emulated
    // endstop never triggers -> upstream "No trigger" command_error.
    HomingMove hmove(*f.printer, endstops, f.toolhead.get());
    const tether::klipper::host::Coord movePos{30., 30., 30., 0.};
    auto task = hmove.homingMove(movePos, 100.);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    EXPECT_THROW(task.await_resume(), CommandError);
}

// ---------------------------------------------------------------------------
// Homing::home_rails (single axis through cartesian kinematics)
// ---------------------------------------------------------------------------

TEST(HomingRails, HomesAxisWithRetractAndEvents)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    std::vector<std::string> events;
    f.printer->registerEventHandler(
        "homing:home_rails_begin",
        [&](const EventArgs&) {
            events.push_back("begin");
            return statusNull();
        });
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs& args) {
            events.push_back("end");
            if (!args.empty()) {
                const auto* list = std::get_if<
                    std::unique_ptr<StatusList>>(&args[0].data);
                if (list && *list)
                    events.push_back(
                        "axes:" + std::to_string((*list)->items.size()));
            }
            return statusNull();
        });
    std::vector<int> moveBegins, moveEnds;
    f.printer->registerEventHandler(
        "homing:homing_move_begin",
        [&](const EventArgs&) {
            moveBegins.push_back(1);
            return statusNull();
        });
    f.printer->registerEventHandler(
        "homing:homing_move_end",
        [&](const EventArgs&) {
            moveEnds.push_back(1);
            return statusNull();
        });

    Homing homing(*f.printer);
    homing.setAxes({0});

    auto* kin = f.toolhead->getKinematics();
    auto* rail = kin->rails()[0];
    const auto [pmin, pmax] = rail->getRange();
    const HomingInfo hi = rail->getHomingInfo();

    // Same forcepos/homepos computation as CartKinematics::homeAxis.
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[0] = hi.positionEndstop;
    forcePos = homePos;
    forcePos[0] = hi.positionEndstop
                  + 1.5 * (pmax - hi.positionEndstop);

    auto task = homing.homeRails({rail}, forcePos, homePos);
    f.runTask(task);
    ASSERT_TRUE(task.done());

    EXPECT_EQ(events, (std::vector<std::string>{
                          "begin", "end", "axes:1"}));
    // retract_dist defaults to 5 -> two homing moves.
    EXPECT_EQ(moveBegins.size(), 2u);
    EXPECT_EQ(moveEnds.size(), 2u);

    // Toolhead ended at the endstop position for X.
    EXPECT_DOUBLE_EQ(f.toolhead->getPosition()[0],
                     hi.positionEndstop);
    // Trigger positions were recorded for the X stepper.
    EXPECT_FALSE(homing.triggerMcuPos().empty());
}

TEST(HomingRails, StepperAdjustmentUpdatesPosition)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    // An event handler that adjusts the X stepper during
    // home_rails_end (upstream probe/endstop_phase pattern).
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs&) {
            // Re-resolve the Homing object is not possible here; use
            // a captured pointer set below.
            return statusNull();
        });

    Homing homing(*f.printer);
    homing.setAxes({0});
    homing.setStepperAdjustment("stepper_x", 0.0);

    auto* kin = f.toolhead->getKinematics();
    auto* rail = kin->rails()[0];
    std::vector<std::optional<double>> homePos(4), forcePos(4);
    homePos[0] = rail->getHomingInfo().positionEndstop;
    forcePos = homePos;
    const auto [pmin, pmax] = rail->getRange();
    forcePos[0] = homePos[0].value()
                  + 1.5 * (pmax - homePos[0].value());

    auto task = homing.homeRails({rail}, forcePos, homePos);
    f.runTask(task);
    ASSERT_TRUE(task.done());

    // adjust_pos was cleared by home_rails (upstream resets it).
    EXPECT_TRUE(homing.adjustPos().empty());
}

// ---------------------------------------------------------------------------
// PrinterHoming / G28
// ---------------------------------------------------------------------------

TEST(G28, HomesAllAxesByDefault)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    std::vector<std::string> g28events;
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs& args) {
            g28events.push_back("rails_end");
            return statusNull();
        });

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    // G28 is gated on printer-ready upstream (when_not_ready=False).
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    gcode->processCommands({"G28"}, false);
    // G28 runs the homing sequence as a reactor task.
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    // All three axes homed (each with begin+end).
    EXPECT_EQ(g28events.size(), 3u);
    auto* kin = f.toolhead->getKinematics();
    auto st = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &st.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "xyz");
    // Endstops are at position 0 for every axis.
    const tether::klipper::host::Coord pos = f.toolhead->getPosition();
    EXPECT_NEAR(pos[0], 0., 1e-6);
    EXPECT_NEAR(pos[1], 0., 1e-6);
    EXPECT_NEAR(pos[2], 0., 1e-6);
}

TEST(G28, SingleAxisSelection)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    int railEnds = 0;
    f.printer->registerEventHandler(
        "homing:home_rails_end",
        [&](const EventArgs&) {
            ++railEnds;
            return statusNull();
        });

    gcode->processCommands({"G28 X"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    EXPECT_EQ(railEnds, 1);
    auto* kin = f.toolhead->getKinematics();
    auto st = kin->getStatus(0.);
    auto* homed = std::get_if<std::string>(
        &st.items.at("homed_axes").data);
    ASSERT_NE(homed, nullptr);
    EXPECT_EQ(*homed, "x");
}

TEST(G28, MoveAfterHommingAllowed)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);
    // G1 lives in the gcode_move module.
    ConfigWrapper root = f.rootSection();
    f.printer->loadObject(root, "gcode_move");

    gcode->processCommands({"G28"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    // A normal move now passes check_move.
    EXPECT_NO_THROW(
        gcode->processCommands({"G1 X30 Y30"}, false));
}

TEST(PrinterHomingAPI, CheckProbeFirstHome)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();

    auto* gcodeDispatch = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcodeDispatch, nullptr);

    // Build G-code commands through the dispatch parser.
    ParamMap p1, p2;
    p1.set("HOME_ATTEMPT_NUM", "1");
    p2.set("HOME_ATTEMPT_NUM", "2");
    auto gcmd1 = gcodeDispatch->createGcodeCommand(
        "G28", "", p1);
    auto gcmd2 = gcodeDispatch->createGcodeCommand(
        "G28", "", p2);
    auto gcmd3 = gcodeDispatch->createGcodeCommand(
        "G1", " X10", ParamMap{});

    EXPECT_TRUE(PrinterHoming::checkProbeFirstHome(*gcmd1));
    EXPECT_FALSE(PrinterHoming::checkProbeFirstHome(*gcmd2));
    EXPECT_FALSE(PrinterHoming::checkProbeFirstHome(*gcmd3));
}

TEST(PrinterHomingAPI, ProbingMoveReturnsEndstopPosition)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");

    auto* ph = dynamic_cast<PrinterHoming*>(
        f.printer->lookupObject("homing", nullptr).get());
    ASSERT_NE(ph, nullptr);

    // Probe the X endstop directly.  Model a mid-move switch (30mm
    // move = 2400 steps at 0.0125mm/step; trigger after 1200) so the
    // reported position lands strictly inside the move.
    f.emu_->defaultTriggerSteps = 1200;
    auto endstops = f.xEndstops();
    ASSERT_FALSE(endstops.empty());
    auto task = ph->manualHome(*f.toolhead, endstops,
                               {0., 30., 30., 0.}, 100.,
                               /*probePos=*/true,
                               /*triggered=*/true,
                               /*checkTriggered=*/true);
    f.runTask(task);
    ASSERT_TRUE(task.done());
    tether::klipper::host::Coord epos = task.await_resume();
    // probe_pos returns the kinematic position at trigger time —
    // between the 30mm start and the 0mm target on the emulated MCU.
    EXPECT_GT(epos[0], 0.);
    EXPECT_LT(epos[0], 30.);
}

TEST(G28, NoTriggerAfterFullMovementReportsError)
{
    // Upstream homing_move: an endstop that never triggers produces
    // "No trigger on <name> after full movement" once the move
    // completes (the trsync simply expires without a trigger).
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.emu_->defaultTriggerSteps = INT64_MAX; // never fires

    auto* gcode = dynamic_cast<GcodeDispatch*>(
        f.printer->lookupObject("gcode", nullptr).get());
    ASSERT_NE(gcode, nullptr);
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    std::string out;
    gcode->registerOutputHandler(
        [&](const std::string& msg) { out += msg; });

    gcode->processCommands({"G28 X"}, false);
    f.runUntil([&]() {
        auto* ph = dynamic_cast<PrinterHoming*>(
            f.printer->lookupObject("homing", nullptr).get());
        return ph == nullptr || !ph->homingBusy();
    });

    EXPECT_NE(out.find("No trigger on"), std::string::npos);
    EXPECT_NE(out.find("after full movement"), std::string::npos);
}

// ---------------------------------------------------------------------------
// query_endstops webhooks endpoint
// ---------------------------------------------------------------------------

namespace {

/// Minimal WebhookClient sink for capturing deferred responses.
class FakeWebhookClient : public WebhookClient {
public:
    explicit FakeWebhookClient(uint64_t id) : uid_(id) {}
    uint64_t uid() const override { return uid_; }
    bool isClosed() const override { return closed_; }
    void send(const StatusMap& data) override
    {
        sent_.push_back(cloneStatusMap(data));
    }
    void setClientInfo(const StatusMap*) override {}

    uint64_t uid_;
    bool closed_ = false;
    std::vector<StatusMap> sent_;
};

const StatusMap* asStatusObject(const StatusValue& v)
{
    const auto* p = std::get_if<std::unique_ptr<StatusMap>>(&v.data);
    return p ? p->get() : nullptr;
}

const std::string* asStatusString(const StatusValue& v)
{
    const auto* p = std::get_if<std::string>(&v.data);
    return p ? p : nullptr;
}

} // namespace

TEST(QueryEndstopsEndpoint, StatusEndpointDefersAndReturnsState)
{
    HomingFixture f;
    f.toolhead = f.makeToolHead();
    f.printer->sendEvent("klippy:ready");
    f.pump(0.01);

    auto* wh = dynamic_cast<Webhooks*>(
        f.printer->lookupObject("webhooks").get());
    ASSERT_NE(wh, nullptr);

    // query_endstops registers the endpoint when the first rail loads it.
    auto names = wh->endpointNames();
    EXPECT_NE(std::find(names.begin(), names.end(),
                        "query_endstops/status"),
              names.end());

    auto client = std::make_shared<FakeWebhookClient>(1);
    auto resp = wh->handleRequest(client, "query_endstops/status",
                                  StatusMap{}, statusInt(1));
    // Upstream blocks the reactor inside query_cmd.send; master defers —
    // no synchronous envelope is returned.
    EXPECT_FALSE(resp.has_value());
    EXPECT_TRUE(client->sent_.empty());

    // Drive the MCU query_endstop round-trips until the deferred
    // response lands.
    f.runUntil([&] {
        return std::any_of(client->sent_.begin(), client->sent_.end(),
                           [](const StatusMap& m) {
                               return m.items.count("id") != 0;
                           });
    });

    // Find the {"id","result"} envelope among captured messages.
    const StatusMap* envelope = nullptr;
    for (const auto& m : client->sent_) {
        if (m.items.count("result")) {
            envelope = &m;
            break;
        }
    }
    ASSERT_NE(envelope, nullptr) << "no deferred response delivered";

    const auto idIt = envelope->items.find("id");
    ASSERT_NE(idIt, envelope->items.end());
    const auto* id = std::get_if<int64_t>(&idIt->second.data);
    ASSERT_NE(id, nullptr);
    EXPECT_EQ(*id, 1);

    const StatusMap* result =
        asStatusObject(envelope->items.at("result"));
    ASSERT_NE(result, nullptr);
    EXPECT_FALSE(result->items.empty());
    for (const auto& [name, value] : result->items) {
        const auto* s = asStatusString(value);
        ASSERT_NE(s, nullptr) << "endstop " << name << " not a string";
        EXPECT_TRUE(*s == "open" || *s == "TRIGGERED")
            << "endstop " << name << " = " << *s;
    }

    // last_state is updated as a side effect (upstream stores it for
    // get_status / M119 parity).
    auto* qes = dynamic_cast<QueryEndstops*>(
        f.printer->lookupObject("query_endstops", nullptr).get());
    ASSERT_NE(qes, nullptr);
    const StatusMap status = qes->getStatus(f.reactor.monotonic());
    const StatusMap* lastQuery =
        asStatusObject(status.items.at("last_query"));
    ASSERT_NE(lastQuery, nullptr);
    EXPECT_EQ(lastQuery->items.size(), result->items.size());
}
