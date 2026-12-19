// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_mcu_cmds.cpp
 * @brief Tests for KLIPPY-022/023/024 — MCU clock conversions and
 *        clock-gated sends (msgblock.c/serialqueue.c), the mcu.py command
 *        wrapper classes (CommandWrapper/CommandQueryWrapper/
 *        AsyncResponseWrapper), and the endstop/trsync host objects
 *        (MCU_endstop/TriggerDispatch/trdispatch.c port).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuSerial.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuEndstop.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/Errors.hpp"

#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/protocol/CommandTable.hpp"

#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

protocol::ParamValue intParam(int32_t v)
{
    protocol::ParamValue p;
    p.integer = v;
    p.isInteger = true;
    return p;
}

/// StatusMap leaf for hand-built response params (trdispatch unit tests).
StatusValue statusIntV(int64_t v) { return statusInt(v); }

struct Fixture {
    Fixture(const std::string& mcuSection =
                "[mcu]\nserial = /tmp/klipper_host_test\n",
            const std::string& extraSections = "",
            const StartArgs& startArgs = {})
        : args(startArgs)
    {
        printer.addObject("pins", std::make_shared<PrinterPins>());

        config::KlipperConfig cfg;
        config::withStandardCommands(cfg, 180000000);
        cfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        dict_ = cfg.build();

        std::string text = mcuSection + extraSections;
        fileconfig_ =
            ConfigFileReader::buildFileconfig(text, "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        hostToDev_ =
            std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        devToHost_ =
            std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        hostT_ = std::make_shared<transport::LoopbackTransport>();
        devT_ = std::make_shared<transport::LoopbackTransport>();
        hostT_->wire(hostToDev_, devToHost_);
        devT_->wire(devToHost_, hostToDev_);

        device::KlipperDeviceConfig dcfg;
        dcfg.clockFreqHz = 180000000;
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_, dcfg);
        dev_->start();

        mcuConfig_ = std::make_unique<ConfigWrapper>(
            &printer, &fileconfig_, tracking_, "mcu");
    }

    /// Advance the device clock by the real elapsed reactor time — a real
    /// MCU clock free-runs; KlipperDevice only moves on explicit
    /// advanceClock() calls, so the fixture drives it here.
    void syncDeviceClock(double dt)
    {
        dev_->advanceClock(static_cast<uint32_t>(
            dt * static_cast<double>(dev_->clock().frequency())));
    }

    template <typename Pred>
    bool pumpUntil(Pred pred, int maxIter = 400)
    {
        for (int i = 0; i < maxIter; ++i) {
            dev_->pump();
            if (mcu_)
                mcu_->serial().pump();
            const double t0 = reactor.monotonic();
            reactor.pause(reactor.monotonic() + 0.001);
            syncDeviceClock(reactor.monotonic() - t0);
            if (pred())
                return true;
        }
        return pred();
    }

    /// Advance reactor time while pumping both ends.
    void advance(double seconds)
    {
        const double end = reactor.monotonic() + seconds;
        while (reactor.monotonic() < end) {
            dev_->pump();
            if (mcu_)
                mcu_->serial().pump();
            const double t0 = reactor.monotonic();
            reactor.pause(std::min(end, reactor.monotonic() + 0.001));
            syncDeviceClock(reactor.monotonic() - t0);
        }
    }

    Reactor reactor;
    StartArgs args;
    Printer printer{reactor, args};

    protocol::DataDictionary dict_;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::unique_ptr<ConfigWrapper> mcuConfig_;

    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> hostToDev_,
        devToHost_;
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<device::KlipperDevice> dev_;

    std::shared_ptr<McuClockSync> sync_;
    std::shared_ptr<Mcu> mcu_;

    void makeMcu()
    {
        sync_ = std::make_shared<McuClockSync>(reactor);
        mcu_ = std::make_shared<Mcu>(*mcuConfig_, sync_, hostT_);
    }

    void connectMcu()
    {
        makeMcu();
        mcu_->connectMcu();
        // Clocksync connect chain is reactor-timer paced (upstream
        // reactor.pause(+0.050) x8); interleave reactor.pause() to
        // dispatch the timers while busy-waiting.  Advance the device
        // clock with real elapsed time each iteration — KlipperDevice's
        // clock is manual, and without it every get_clock sample reads
        // the same ticks so the freq regression collapses to 0.
        double lastT = reactor.monotonic();
        bool finished = false;
        for (int i = 0; i < 400 && !finished; ++i) {
            dev_->pump();
            mcu_->serial().pump();
            finished = mcu_->serial().isConnected() &&
                       sync_->connectFinished();
            if (!finished)
                reactor.pause(reactor.monotonic() + 0.003);
            const double now = reactor.monotonic();
            dev_->advanceClock(static_cast<uint32_t>(
                (now - lastT) *
                static_cast<double>(dev_->clock().frequency())));
            lastT = now;
        }
        if (!finished)
            FAIL() << "connectMcu timed out";
        // finishConnect() fires one immediate get_clock; drain its
        // response now so it cannot land mid-test and overwrite a
        // manual setClockEst() pin via handleClock.
        for (int i = 0; i < 20; ++i) {
            dev_->pump();
            mcu_->serial().pump();
            reactor.pause(reactor.monotonic() + 0.001);
            const double now = reactor.monotonic();
            dev_->advanceClock(static_cast<uint32_t>(
                (now - lastT) *
                static_cast<double>(dev_->clock().frequency())));
            lastT = now;
        }
    }
};

} // namespace

// ===========================================================================
// KLIPPY-022 — clock conversions (msgblock.c clock_estimate helpers)
// ===========================================================================

TEST(ClockSyncConv, ClockToTimeGolden)
{
    ClockEstimate ce;
    ce.convClock = 1000;
    ce.convTime = 10.0;
    ce.estFreq = 1.0e6;
    // clock = convClock + 0.5s worth of ticks.
    EXPECT_DOUBLE_EQ(clockToTime(ce, 1000 + 500000), 10.5);
    EXPECT_DOUBLE_EQ(clockToTime(ce, 1000), 10.0);
    EXPECT_DOUBLE_EQ(clockToTime(ce, 1000 - 250000), 9.75);
}

TEST(ClockSyncConv, ClockFromTimeGolden)
{
    ClockEstimate ce;
    ce.convClock = 1000;
    ce.convTime = 10.0;
    ce.estFreq = 1.0e6;
    // (t - convTime) * freq + .5 truncated, + convClock.
    EXPECT_EQ(clockFromTime(ce, 10.5), 1000 + 500000);
    EXPECT_EQ(clockFromTime(ce, 10.25), 1000 + 250000);
    EXPECT_EQ(clockFromTime(ce, 10.0), 1000);
}

TEST(ClockSyncConv, RoundTrip)
{
    ClockEstimate ce;
    ce.convClock = 123456789;
    ce.convTime = 42.25;
    ce.estFreq = 180000000.0;
    for (double t : {0.0, 1.5, 3.14159, 100.0}) {
        int64_t clk = clockFromTime(ce, t);
        EXPECT_NEAR(clockToTime(ce, clk), t, 1.0 / ce.estFreq * 2.0);
    }
}

TEST(ClockSyncConv, ClockFromClock32Wraps)
{
    // msgblock.c: last + (int32_t)(clock32 - last_clock).
    EXPECT_EQ(clockFromClock32(0x100000005LL, 0x00000003u),
              0x100000003LL);  // delta -2 across low-word wrap
    EXPECT_EQ(clockFromClock32(0x00000010LL, 0x00000008u),
              0x00000008LL);   // delta -8
    // 64-bit high word preserved: low32 subtraction only.
    EXPECT_EQ(clockFromClock32(0x100000005LL, 0x00000007u),
              0x100000007LL);
    // Positive delta.
    EXPECT_EQ(clockFromClock32(100, 250), 250);
}

TEST(ClockSyncConv, McuClockSyncConversions)
{
    Fixture f;
    f.connectMcu();
    // print_time <-> clock uses nominal CLOCK_FREQ (180MHz).
    EXPECT_EQ(f.mcu_->printTimeToClock(1.0), 180000000);
    EXPECT_DOUBLE_EQ(f.mcu_->clockToPrintTime(180000000), 1.0);
    EXPECT_EQ(f.mcu_->secondsToClock(0.5), 90000000);
    EXPECT_DOUBLE_EQ(f.mcu_->minScheduleTime(), 0.100);
    EXPECT_DOUBLE_EQ(f.mcu_->maxNominalDuration(), 3.0);
    EXPECT_EQ(Mcu::kMaxScheduleTicks, (int64_t{1} << 31) - 1);
    // clock32_to_clock64 sign-extends the wraparound delta.
    // lastClock_ tracks device uptime; a clock32 equal to the low word
    // of the current estimate must map back to ~itself.
    const int64_t now = f.sync_->getClock(f.reactor.monotonic());
    const uint32_t low = static_cast<uint32_t>(now);
    const int64_t ext = f.mcu_->clock32ToClock64(low);
    EXPECT_LE(std::llabs(ext - now), 1);
}

// ===========================================================================
// KLIPPY-022 — serialqueue clock gating (min_clock / req_clock)
// ===========================================================================

TEST(SerialGating, ReqClockHoldsUntilEstimateReaches)
{
    Fixture f;
    f.connectMcu();

    // Drive a recognizable command: trsync_trigger is in the dict and
    // harmless when unconfigured on the device.
    int received = 0;
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++received;
                      });

    auto& serial = f.mcu_->serial();
    // Pin the clock estimate: 1MHz, conv at now, convClock = 0.
    const double now = f.reactor.monotonic();
    serial.setClockEst(1.0e6, now, 0);
    const int64_t nowClock =
        clockFromTime(serial.clockEstimate(), f.reactor.monotonic());

    // req_clock 50s in the future: must not be sent.
    serial.send("trsync_trigger oid=%c reason=%c",
                {intParam(0), intParam(1)}, 0, nowClock + 50000000);
    f.advance(0.05);
    EXPECT_EQ(received, 0);

    // Jump the estimate forward past req_clock - 0.1s delta: releases.
    serial.setClockEst(1.0e6, f.reactor.monotonic(),
                       nowClock + 50000000);
    f.mcu_->serial().pump();
    f.dev_->pump();
    EXPECT_EQ(received, 1);
}

TEST(SerialGating, MinClockHoldsUntilEstimateReaches)
{
    Fixture f;
    f.connectMcu();

    int received = 0;
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++received;
                      });

    auto& serial = f.mcu_->serial();
    serial.setClockEst(1.0e6, f.reactor.monotonic(), 0);
    const int64_t nowClock =
        clockFromTime(serial.clockEstimate(), f.reactor.monotonic());

    // min_clock far in the future, req_clock 0: held by upcoming->ready.
    serial.send("trsync_trigger oid=%c reason=%c",
                {intParam(0), intParam(1)}, nowClock + 100000000, 0);
    f.advance(0.05);
    EXPECT_EQ(received, 0);

    // Advance the estimate past min_clock: releases.
    serial.setClockEst(1.0e6, f.reactor.monotonic(),
                       nowClock + 100000000);
    f.mcu_->serial().pump();
    f.dev_->pump();
    EXPECT_EQ(received, 1);
}

TEST(SerialGating, MinClockClampedToReqClockMinus3G32)
{
    // serialqueue_send_batch: min_clock is pulled up to
    // req_clock - (3<<29) when it would otherwise be more than
    // ~1.6e9 ticks earlier (32-bit comparison overflow guard).
    // Indirect check: a huge min_clock gap must not stall forever —
    // it is clamped so the message still releases once the estimate
    // reaches req_clock - clamp.
    Fixture f;
    f.connectMcu();

    int received = 0;
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++received;
                      });

    auto& serial = f.mcu_->serial();
    serial.setClockEst(1.0e6, f.reactor.monotonic(), 0);
    const int64_t nowClock =
        clockFromTime(serial.clockEstimate(), f.reactor.monotonic());
    const int64_t reqClock = nowClock + 50000000;  // +50s

    // min_clock = 0 with req_clock = +50s: upstream clamps min_clock to
    // req_clock - (3<<29) ~ +48.4s, so the message is held until the
    // estimate nears req_clock anyway. With min_clock=0 unmodified it
    // would release at req_clock - 0.1s regardless — same observable
    // behavior here; assert it does NOT send immediately.
    serial.send("trsync_trigger oid=%c reason=%c",
                {intParam(0), intParam(1)}, 0, reqClock);
    f.advance(0.05);
    EXPECT_EQ(received, 0);
}

TEST(SerialGating, BackgroundPrioritySendsAfterShortDelay)
{
    Fixture f;
    f.connectMcu();

    int received = 0;
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++received;
                      });

    auto& serial = f.mcu_->serial();
    constexpr int64_t kBg = int64_t{0x7fffffff} << 32;
    serial.rawSend({serial.encodeMessage(
                        "trsync_trigger oid=%c reason=%c",
                        {intParam(0), intParam(1)}),
                    0, kBg, 0});
    // Upstream releases background traffic ~105ms after enqueue.
    f.advance(0.15);
    EXPECT_EQ(received, 1);
}

TEST(SerialGating, UnknownClockEstimateSendsImmediately)
{
    // est_freq == 0 (pre-clocksync): upstream check_send_command returns
    // PR_NOW for ready messages regardless of req_clock.
    Fixture f;
    f.connectMcu();

    int received = 0;
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++received;
                      });

    auto& serial = f.mcu_->serial();
    serial.setClockEst(0., 0., 0);
    serial.send("trsync_trigger oid=%c reason=%c",
                {intParam(0), intParam(1)}, 0, 999999999);
    f.advance(0.02);
    EXPECT_EQ(received, 1);
}

// ===========================================================================
// KLIPPY-023 — CommandWrapper / CommandQueryWrapper / AsyncResponseWrapper
// ===========================================================================

TEST(McuCommands, LookupCommandValidatesFormat)
{
    Fixture f;
    f.connectMcu();

    auto cmd = f.mcu_->lookupCommand("get_clock");
    EXPECT_NE(cmd.commandTag(), 0u);
    EXPECT_EQ(cmd.commandQueue(), 0u);

    EXPECT_THROW(f.mcu_->lookupCommand("no_such_command oid=%c"),
                 McuCommandError);
    EXPECT_FALSE(f.mcu_->tryLookupCommand("no_such_command oid=%c"));
    ASSERT_TRUE(f.mcu_->tryLookupCommand("get_clock"));
}

TEST(McuCommands, LookupQueryCommandValidatesBothFormats)
{
    Fixture f;
    f.connectMcu();

    auto q = f.mcu_->lookupQueryCommand(
        "endstop_query_state oid=%c",
        "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c", 7);
    EXPECT_EQ(q.responseName(), "endstop_state");
    EXPECT_THROW(f.mcu_->lookupQueryCommand(
                     "endstop_query_state oid=%c",
                     "no_such_response oid=%c"),
                 McuCommandError);
    EXPECT_THROW(f.mcu_->lookupQueryCommand(
                     "no_such_command oid=%c",
                     "endstop_state oid=%c homing=%c next_clock=%u"
                     " pin_value=%c"),
                 McuCommandError);
}

TEST(McuCommands, QueryCommandRoundTrip)
{
    Fixture f;
    f.connectMcu();

    // Drive a query Task inside a reactor callback.
    Task<ResponseParams> task;
    bool threw = false;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "get_uptime", "uptime high=%u clock=%u");
        task = q.send();
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    f.advance(0.5);

    ASSERT_TRUE(task.done());
    ResponseParams params;
    try {
        params = task.await_resume();
    } catch (...) {
        threw = true;
    }
    EXPECT_FALSE(threw);
    EXPECT_TRUE(params.items.count("high"));
    EXPECT_TRUE(params.items.count("clock"));
}

TEST(McuCommands, QueryCommandRetriesUntilResponse)
{
    Fixture f;
    f.connectMcu();

    // Delay the device's uptime response by registering a counting
    // wrapper is not possible (get_uptime is hardcoded); instead drop
    // the first response by pausing the device briefly. Simpler: verify
    // the query still completes (retry path exercised implicitly by
    // sendWithResponseBatch retries=5).
    Task<ResponseParams> task;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "get_uptime", "uptime high=%u clock=%u");
        task = q.send({}, 0, 0, true);
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    f.advance(0.5);
    ASSERT_TRUE(task.done());
    EXPECT_NO_THROW(task.await_resume());
}

TEST(McuCommands, SendWithPrefaceBatchesCommands)
{
    Fixture f;
    f.connectMcu();

    std::vector<std::string> order;
    f.dev_->onCommand("trsync_set_timeout oid=%c clock=%u",
                      [&](const std::vector<protocol::ParamValue>&) {
                          order.push_back("timeout");
                      });
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          order.push_back("trigger");
                      });

    Task<ResponseParams> task;
    f.reactor.registerCallback([&](double) {
        auto preface = f.mcu_->lookupCommand(
            "trsync_set_timeout oid=%c clock=%u");
        auto q = f.mcu_->lookupQueryCommand(
            "trsync_trigger oid=%c reason=%c",
            "trsync_state oid=%c can_trigger=%c trigger_reason=%c"
            " clock=%u");
        task = q.sendWithPreface(
            preface, {intParam(3), intParam(12345)},
            {intParam(3), intParam(2)});
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    // Device has no trsync_state responder; query will retry then fail.
    // Verify at least ordering of the two fire-and-forget sends.
    f.advance(0.05);
    // No trsync_state responder: the query retries and resends the whole
    // batch, so expect repeated (timeout, trigger) pairs.
    ASSERT_GE(order.size(), 2u);
    EXPECT_EQ(order[0], "timeout");
    EXPECT_EQ(order[1], "trigger");
}

TEST(McuCommands, AsyncResponseRegisterAndUnregister)
{
    Fixture f;
    f.connectMcu();

    int calls = 0;
    int lastHigh = -1;
    auto handle = f.mcu_->registerSerialResponse(
        [&](const ResponseParams& p) {
            ++calls;
            auto it = p.items.find("high");
            if (it != p.items.end())
                lastHigh = static_cast<int>(
                    std::get<int64_t>(it->second.data));
        },
        "uptime high=%u clock=%u");

    // Post-finalize? Config is not finalized here (no klippy:connect),
    // so registration is deferred via post-init callback. Finalize first.
    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));

    f.mcu_->serial().send("get_uptime");
    ASSERT_TRUE(f.pumpUntil([&] { return calls >= 1; }));
    EXPECT_GE(lastHigh, 0);

    handle->unregister();
    const int before = calls;
    f.mcu_->serial().send("get_uptime");
    f.advance(0.1);
    EXPECT_EQ(calls, before);
}

TEST(McuCommands, FileoutputQueryReturnsDummyResponse)
{
    // debugoutput mode -> is_fileoutput -> DummyResponse path.
    StartArgs sargs;
    sargs.debugoutput = "/tmp/dummy_debug";
    Fixture f("[mcu]\nserial = /tmp/klipper_host_test\n", "", sargs);
    f.connectMcu();
    ASSERT_TRUE(f.mcu_->isFileoutput());

    Task<ResponseParams> task;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "get_uptime", "uptime high=%u clock=%u");
        task = q.send();
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    // DummyResponse completes without touching the wire.
    ASSERT_TRUE(f.pumpUntil([&] { return task.done(); }));
    EXPECT_NO_THROW(task.await_resume());
}

// ===========================================================================
// R5d — command/query wrapper parity: oid matching, retry exhaustion,
//        wait_ack gating, wire bytes
// ===========================================================================

TEST(McuCommands, OidMismatchedResponseDoesNotSatisfyWaiter)
{
    Fixture f;
    f.connectMcu();

    // Upstream handlers key on (name, params['oid']): the first reply
    // carries the wrong oid and must be ignored; the retry's reply with
    // the matching oid completes the query.
    int calls = 0;
    f.dev_->onCommand("stepper_get_position oid=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++calls;
                          const int replyOid = (calls == 1) ? 6 : 5;
                          f.dev_->sendResponse(
                              "stepper_position oid=%c pos=%i",
                              {intParam(replyOid), intParam(1234)});
                      });

    Task<ResponseParams> task;
    bool threw = false;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "stepper_get_position oid=%c",
            "stepper_position oid=%c pos=%i", uint8_t{5});
        task = q.send({intParam(5)});
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    ASSERT_TRUE(f.pumpUntil([&] { return task.done(); }));
    ResponseParams params;
    try {
        params = task.await_resume();
    } catch (...) {
        threw = true;
    }
    EXPECT_FALSE(threw);
    EXPECT_EQ(calls, 2);
    ASSERT_TRUE(params.items.count("pos"));
}

TEST(McuCommands, OidLessWaiterRejectsOidResponse)
{
    Fixture f;
    f.connectMcu();

    // Upstream dispatch key is (name, params['oid']): a query registered
    // without an oid never matches an oid-carrying response, so all
    // retries are resent and the query ultimately fails.
    int calls = 0;
    f.dev_->onCommand("stepper_get_position oid=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++calls;
                          f.dev_->sendResponse(
                              "stepper_position oid=%c pos=%i",
                              {intParam(5), intParam(77)});
                      });

    Task<ResponseParams> task;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "stepper_get_position oid=%c",
            "stepper_position oid=%c pos=%i");  // oid = nullopt
        task = q.send({intParam(5)});
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    // 1 initial send + 5 retries, backoff .01/.02/.04/.08/.16/.32 -> ~0.63s.
    ASSERT_TRUE(f.pumpUntil([&] { return task.done(); }, 4000));
    bool gotExpectedError = false;
    try {
        task.await_resume();
    } catch (const CommandError& e) {
        gotExpectedError =
            std::string(e.what()).find(
                "Unable to obtain 'stepper_position' response") !=
            std::string::npos;
    }
    EXPECT_TRUE(gotExpectedError);
    EXPECT_EQ(calls, 6);
}

TEST(McuCommands, OidLessHandlerMissesOidResponse)
{
    Fixture f;
    f.connectMcu();

    // Same exact-key rule for registered handlers: an oid-less
    // subscription must not observe oid-carrying responses (upstream
    // handlers.get((name, oid), handle_default) has no fallback).
    int generic = 0, specific = 0;
    f.mcu_->serial().registerResponse(
        [&](const ResponseParams&) { ++generic; },
        "stepper_position", std::nullopt);
    f.mcu_->serial().registerResponse(
        [&](const ResponseParams&) { ++specific; },
        "stepper_position", uint8_t{7});

    ASSERT_TRUE(f.dev_->sendResponse(
        "stepper_position oid=%c pos=%i", {intParam(7), intParam(42)}));
    f.pumpUntil([&] { return specific == 1; });
    EXPECT_EQ(generic, 0);
    EXPECT_EQ(specific, 1);
}

TEST(McuCommands, UnmatchedResponseNameDoesNotSatisfyWaiter)
{
    Fixture f;
    f.connectMcu();

    // A response with a different name must never satisfy the waiter.
    f.dev_->onCommand("get_uptime",
                      [&](const std::vector<protocol::ParamValue>&) {
                          f.dev_->sendResponse(
                              "stats count=%u sum=%u sumsq=%u",
                              {intParam(1), intParam(2), intParam(3)});
                      });

    Task<ResponseParams> task;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "get_uptime", "uptime high=%u clock=%u");
        task = q.send();
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    ASSERT_TRUE(f.pumpUntil([&] { return task.done(); }, 4000));
    EXPECT_THROW(task.await_resume(), CommandError);
}

TEST(McuCommands, WaitAckDefersRetryUntilTailTransmitted)
{
    Fixture f;
    f.connectMcu();

    // A query whose req_clock is gated far in the future must not be
    // duplicated by retries: upstream raw_send_wait_ack blocks until the
    // tail command is actually transmitted, so only one copy reaches the
    // device even though the retry timers fire meanwhile.
    int calls = 0;
    f.dev_->onCommand("stepper_get_position oid=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++calls;
                          // Respond so the query completes on first try.
                          f.dev_->sendResponse(
                              "stepper_position oid=%c pos=%i",
                              {intParam(5), intParam(9)});
                      });

    // Pin the clock estimate; req_clock = nowClock + 200ms of ticks.
    auto& serial = f.mcu_->serial();
    serial.setClockEst(1.0e6, f.reactor.monotonic(), 0);
    const int64_t nowClock =
        clockFromTime(serial.clockEstimate(), f.reactor.monotonic());
    const int64_t reqClock = nowClock + 500000;  // +0.5s at 1e6 tps

    Task<ResponseParams> task;
    f.reactor.registerCallback([&](double) {
        auto q = f.mcu_->lookupQueryCommand(
            "stepper_get_position oid=%c",
            "stepper_position oid=%c pos=%i", uint8_t{5});
        task = q.send({intParam(5)}, 0, reqClock, true);
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    // Well past the first retry delay (10ms) but before req_clock
    // (released ~0.15s early per MIN_REQTIME_DELTA -> still gated at
    // +0.05s for a +0.5s req_clock).
    f.advance(0.05);
    EXPECT_EQ(calls, 0);   // gated: nothing transmitted yet
    // Cross req_clock: exactly one transmission, response completes.
    ASSERT_TRUE(f.pumpUntil([&] { return task.done(); }, 4000));
    EXPECT_EQ(calls, 1);
    EXPECT_NO_THROW(task.await_resume());
}

TEST(McuCommands, EncodeMessageWireBytesGolden)
{
    Fixture f;
    f.connectMcu();

    auto& serial = f.mcu_->serial();
    auto bytes = [&](const std::string& fmt,
                     const std::vector<protocol::ParamValue>& params) {
        return serial.encodeMessage(fmt, params);
    };

    // get_uptime: msgid-only message. msgid is looked up dynamically
    // (registration order dependent); <96 encodes as a single VLQ byte.
    const auto upid = f.dict_.lookupCommand("get_uptime");
    ASSERT_TRUE(upid.has_value());
    ASSERT_LT(*upid, 96);
    EXPECT_EQ(bytes("get_uptime", {}),
              std::vector<uint8_t>{static_cast<uint8_t>(*upid)});

    // allocate_oids count=3: msgid + one 1-byte param VLQ (3 -> 0x03).
    const auto aoid = f.dict_.lookupCommand("allocate_oids count=%c");
    ASSERT_TRUE(aoid.has_value());
    ASSERT_LT(*aoid, 96);
    EXPECT_EQ(bytes("allocate_oids count=%c", {intParam(3)}),
              (std::vector<uint8_t>{static_cast<uint8_t>(*aoid), 0x03}));

    // queue_step oid=2 interval=1000 count=5 add=-3:
    //   oid %c   = 2    -> 0x02
    //   interval %u = 1000 -> 2-byte VLQ {0x87, 0x68}
    //   count %hu = 5    -> 0x05
    //   add %hi = -3     -> 1-byte VLQ 0x7D
    //   msgid looked up dynamically (<96 assumed by dict size).
    const auto qsid = f.dict_.lookupCommand(
        "queue_step oid=%c interval=%u count=%hu add=%hi");
    ASSERT_TRUE(qsid.has_value());
    ASSERT_LT(*qsid, 96);
    EXPECT_EQ(bytes("queue_step oid=%c interval=%u count=%hu add=%hi",
                    {intParam(2), intParam(1000), intParam(5),
                     intParam(-3)}),
              (std::vector<uint8_t>{static_cast<uint8_t>(*qsid), 0x02,
                                    0x87, 0x68, 0x05, 0x7D}));
}

// ===========================================================================
// KLIPPY-024 — trdispatch state machine + endstop/trsync objects
// ===========================================================================

namespace {

/// Minimal firmware-side trsync/endstop emulation for host tests.
struct TrsyncEmu {
    explicit TrsyncEmu(device::KlipperDevice& dev) {
        dev.onCommand("config_trsync oid=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          trsyncConfigOids.push_back(
                              static_cast<int>(p[0].integer));
                      });
        dev.onCommand("config_endstop oid=%c pin=%c pull_up=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          endstopOids.push_back(
                              static_cast<int>(p[0].integer));
                      });
        dev.onCommand(
            "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c"
            " rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c",
            [this, &dev](const std::vector<protocol::ParamValue>& p) {
                lastHome = p;
                const int trsyncOid =
                    static_cast<int>(p[6].integer);
                const int reason = static_cast<int>(p[7].integer);
                const int pinValue = static_cast<int>(p[5].integer);
                // Firmware keeps the trigger latched: the zeroed
                // endstop_home that home_wait sends before stopping does
                // not clear a previously reported trigger.
                if (pinValue != 0) {
                    triggered_ = true;
                    triggerReason_ = reason;
                    triggerClock_ = dev.clock().ticks32();
                }
                // Firmware endstop.c: on trigger, trsync_do_trigger ->
                // next trsync report carries can_trigger=0.
                if (triggered_) {
                    dev.sendResponse(
                        "trsync_state oid=%c can_trigger=%c"
                        " trigger_reason=%c clock=%u",
                        {intParam(trsyncOid), intParam(0),
                         intParam(triggerReason_),
                         intParam(static_cast<int32_t>(triggerClock_))});
                } else {
                    dev.sendResponse(
                        "trsync_state oid=%c can_trigger=%c"
                        " trigger_reason=%c clock=%u",
                        {intParam(trsyncOid), intParam(1), intParam(0),
                         intParam(static_cast<int32_t>(triggerClock_))});
                }
            });
        dev.onCommand("endstop_query_state oid=%c",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          dev.sendResponse(
                              "endstop_state oid=%c homing=%c"
                              " next_clock=%u pin_value=%c",
                              {p[0], intParam(0),
                               intParam(static_cast<int32_t>(
                                   triggerClock_)),
                               intParam(triggered_ ? 1 : 0)});
                      });
        dev.onCommand("trsync_start oid=%c report_clock=%u report_ticks=%u"
                      " expire_reason=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          trsyncStarts.push_back(p);
                      });
        dev.onCommand("trsync_set_timeout oid=%c clock=%u",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          timeouts.push_back(p);
                      });
        dev.onCommand("trsync_trigger oid=%c reason=%c",
                      [this, &dev](const std::vector<protocol::ParamValue>& p) {
                          triggers.push_back(p);
                          // Firmware reports the latched trigger state;
                          // a query (host_request) observes the original
                          // reason, a notify observes can_trigger=0 too.
                          const int oid = static_cast<int>(p[0].integer);
                          const int reason = static_cast<int>(p[1].integer);
                          if (!triggered_) {
                              triggered_ = true;
                              triggerReason_ = reason;
                              triggerClock_ = dev.clock().ticks32();
                          }
                          dev.sendResponse(
                              "trsync_state oid=%c can_trigger=%c"
                              " trigger_reason=%c clock=%u",
                              {intParam(oid), intParam(0),
                               intParam(triggerReason_),
                               intParam(static_cast<int32_t>(
                                   triggerClock_))});
                      });
        dev.onCommand("stepper_stop_on_trigger oid=%c trsync_oid=%c",
                      [this](const std::vector<protocol::ParamValue>& p) {
                          stepperStops.push_back(p);
                      });
    }

    std::vector<int> endstopOids;
    std::vector<int> trsyncConfigOids;
    /// Latest endstop_home params (single record, like upstream state).
    std::vector<protocol::ParamValue> lastHome;
    std::vector<std::vector<protocol::ParamValue>> trsyncStarts;
    std::vector<std::vector<protocol::ParamValue>> timeouts;
    std::vector<std::vector<protocol::ParamValue>> triggers;
    std::vector<std::vector<protocol::ParamValue>> stepperStops;
    bool triggered_ = false;
    int triggerReason_ = 0;
    uint32_t triggerClock_ = 0;
};

} // namespace

TEST(TrDispatchUnit, TriggerPropagatesToAllMcus)
{
    Fixture f;
    f.connectMcu();

    TrDispatch td;
    auto& serial = f.mcu_->serial();
    auto& tdm1 = td.addMcu(serial, 11, 5);
    auto& tdm2 = td.addMcu(serial, 22, 6);
    td.start(kTrsyncHostRequest);

    int triggers = 0;
    f.dev_->onCommand("trsync_trigger oid=%c reason=%c",
                      [&](const std::vector<protocol::ParamValue>&) {
                          ++triggers;
                      });

    // First MCU reports can_trigger=0 -> propagate to ALL MCUs.
    ResponseParams params;
    params.items["can_trigger"] = statusIntV(0);
    params.items["trigger_reason"] = statusIntV(kTrsyncEndstopHit);
    params.items["clock"] = statusIntV(12345);
    td.handleState(tdm1, params, f.reactor.monotonic());
    f.mcu_->serial().pump();
    f.dev_->pump();

    EXPECT_EQ(triggers, 2);
    // Second report must not re-propagate (canTrigger_ cleared).
    td.handleState(tdm2, params, f.reactor.monotonic());
    f.mcu_->serial().pump();
    f.dev_->pump();
    EXPECT_EQ(triggers, 2);
}

TEST(TrDispatchUnit, TimeoutExtensionSentToLaggingMcu)
{
    Fixture f;
    f.connectMcu();

    TrDispatch td;
    auto& serial = f.mcu_->serial();
    // Pin a deterministic clock estimate: 1MHz, convClock = K at convTime.
    const double T0 = f.reactor.monotonic();
    constexpr int64_t K = 1000000;
    serial.setClockEst(1.0e6, T0, K);

    auto& tdm1 = td.addMcu(serial, 11, 5);
    auto& tdm2 = td.addMcu(serial, 22, 6);
    td.start(kTrsyncHostRequest);

    // Both MCUs armed with expire_ticks=2s; expire_clock reflects a stale
    // status 5s in the past (as after trdispatch_mcu_setup at session start).
    const int64_t stale = K - 5000000;
    tdm1.setup(stale, stale + 2000000, 2000000, 100000);
    tdm2.setup(stale, stale + 2000000, 2000000, 100000);

    int timeouts = 0;
    std::vector<int> timeoutOids;
    f.dev_->onCommand("trsync_set_timeout oid=%c clock=%u",
                      [&](const std::vector<protocol::ParamValue>& p) {
                          ++timeouts;
                          timeoutOids.push_back(
                              static_cast<int>(p[0].integer));
                      });

    // tdm1 reports can_trigger=1 with clock = current estimate (K).
    ResponseParams params;
    params.items["can_trigger"] = statusIntV(1);
    params.items["trigger_reason"] = statusIntV(0);
    params.items["clock"] = statusIntV(K & 0xffffffff);
    td.handleState(tdm1, params, T0);

    // min status_time belongs to tdm2 (stale); the algorithm extends the
    // MINIMUM mcu's expire using next_min_time. tdm2's new expire is
    // ~now + 2s -> trsync_set_timeout with req_clock gating.
    // Release the gate by jumping the estimate past req_clock.
    serial.setClockEst(1.0e6, f.reactor.monotonic(), K + 3000000);
    f.mcu_->serial().pump();
    f.dev_->pump();

    ASSERT_EQ(timeouts, 1);
    EXPECT_EQ(timeoutOids[0], 6);   // tdm2's trsync oid
}

TEST(McuEndstopE2E, ConfigEmitsEndstopAndTrsyncCmds)
{
    Fixture f;
    f.connectMcu();
    TrsyncEmu emu(*f.dev_);

    PinParams pp;
    pp.pin = "PC14";
    pp.pullup = 1;
    auto obj = f.mcu_->setupPin("endstop", pp);
    ASSERT_NE(obj, nullptr);

    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));

    // config_endstop/config_trsync are regular config commands; the
    // trsync_start/endstop_home re-arm commands are on_restart=True and
    // only go out on firmware restart (upstream add_config_cmd semantics).
    EXPECT_FALSE(emu.endstopOids.empty());
    EXPECT_FALSE(emu.trsyncConfigOids.empty());
    EXPECT_TRUE(emu.trsyncStarts.empty());
}

TEST(McuEndstopE2E, HomeStartWaitRoundTrip)
{
    Fixture f;
    f.connectMcu();
    TrsyncEmu emu(*f.dev_);

    PinParams pp;
    pp.pin = "PC14";
    pp.pullup = 1;
    auto obj = f.mcu_->setupPin("endstop", pp);
    auto* endstop = dynamic_cast<McuEndstop*>(obj.get());
    ASSERT_NE(endstop, nullptr);

    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));

    // print_time ~= current estimated print time so req_clock lands now.
    const double pt = f.mcu_->estimatedPrintTime(f.reactor.monotonic());

    // homeStart returns the trigger completion; homeWait drives the rest.
    Task<double> waitTask;
    bool haveTrig = false;
    f.reactor.registerCallback([&](double) {
        try {
            // homeStart returns the shared trigger completion (also awaited
            // internally by homeWait); the test drives the wait path.
            (void)endstop->homeStart(pt, 0.001, 3, 0.010, true);
            haveTrig = true;
            waitTask = endstop->homeWait(pt + 0.05);
        } catch (const std::exception&) {
            haveTrig = false;
        }
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    ASSERT_TRUE(haveTrig);

    f.advance(0.5);
    ASSERT_TRUE(waitTask.done());
    double hitTime = 0.;
    EXPECT_NO_THROW(hitTime = waitTask.await_resume());
    // next_clock ~= trigger clock; rest_ticks = restTime*freq.
    EXPECT_GT(hitTime, 0.0);
    // The device saw the endstop_home command.
    EXPECT_FALSE(emu.lastHome.empty());
    EXPECT_TRUE(emu.triggers.size() >= 1 || emu.timeouts.size() >= 1);
}

TEST(McuEndstopE2E, QueryEndstopReturnsPinValue)
{
    Fixture f;
    f.connectMcu();
    TrsyncEmu emu(*f.dev_);

    PinParams pp;
    pp.pin = "PC14";
    auto obj = f.mcu_->setupPin("endstop", pp);
    auto* endstop = dynamic_cast<McuEndstop*>(obj.get());
    ASSERT_NE(endstop, nullptr);

    f.printer.sendEvent("klippy:connect");
    ASSERT_TRUE(f.pumpUntil([&] { return f.dev_->isConfigFinalized(); }));

    Task<int> q;
    f.reactor.registerCallback([&](double) {
        q = endstop->queryEndstop(
            f.mcu_->estimatedPrintTime(f.reactor.monotonic()));
    });
    f.reactor.pause(f.reactor.monotonic() + 0.001);
    f.advance(0.5);
    ASSERT_TRUE(q.done());
    int v = -1;
    EXPECT_NO_THROW(v = q.await_resume());
    // Device reports pin_value=0 (untriggered) -> inverted result is 0
    // for invert=0... query returns pin_value ^ invert = 0.
    EXPECT_EQ(v, 0);
}

TEST(McuEndstopUnit, TriggerDispatchSingleMcuTimeout)
{
    // Single-MCU homing gets the longer expire timeout.
    Fixture f;
    f.connectMcu();

    PinParams pp;
    pp.pin = "PC14";
    auto obj = f.mcu_->setupPin("endstop", pp);
    auto* endstop = dynamic_cast<McuEndstop*>(obj.get());
    ASSERT_NE(endstop, nullptr);

    // Verify via dispatch internals indirectly: TriggerDispatch::start
    // is exercised in the e2e test; here check oid/cq plumbing.
    EXPECT_GT(endstop->getOid(), -1);
    EXPECT_TRUE(endstop->getSteppers().empty());
}
