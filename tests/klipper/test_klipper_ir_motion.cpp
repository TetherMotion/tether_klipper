// Tests for the IR motion runtime: TMIR blocks executed through the
// stock itersolve/stepcompress pipeline via IR-backed calc_position
// callbacks and carrier trapq moves.

#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <vector>

#include "tether/export/GcodeIrCompiler.hpp"
#include "tether/export/MotionIRCodec.hpp"
#include "tether/klipper/motion/ExtruderStepperKinematics.hpp"
#include "tether/klipper/motion/IRMotionDispatch.hpp"
#include "tether/klipper/motion/IRMotionRuntime.hpp"
#include "tether/klipper/motion/StepCompress.hpp"
#include "tether/klipper/motion/TrapQ.hpp"

using namespace tether::klipper::motion;
using namespace GCodeExport;

namespace {

constexpr uint32_t kQueueStepMsgid = 100;
constexpr uint32_t kSetDirMsgid = 101;
constexpr double kFreq = 1.0e6;
constexpr double kStepDistMm = 0.05;

/// Compile a small two-window print and return the decoded document.
IrDocument compileTestDocument() {
    std::string g = "G28\nG90\nM83\n"
        "G1 Z0.2 F600\n"
        "G1 X10 Y10 E0 F3000\n"
        "G1 X50 E1.2 F1800\n"
        "G1 X10 Y10.4 E1.2 F1800\n"
        "G1 X50 Y10.4 E1.2 F1800\n";
    GcodeIrCompileOptions opts;
    opts.windowSegments = 3;  // force multiple windows
    opts.ir.toleranceMm = 0.01;
    opts.ir.velocityToleranceMmS = 0.1;
    auto res = compileGcodeToIr(g, opts);
    EXPECT_TRUE(res.error.empty()) << res.error;
    const auto blob = irEncodeBinary(res.document);
    auto dec = irDecodeBinary(blob);
    EXPECT_TRUE(dec.ok) << dec.error;
    return dec.document;
}

const IrChannelStream* findChannel(const IrBlock& b, std::uint32_t idx) {
    for (const auto& s : b.streams)
        if (s.channelIndex == idx)
            return &s;
    return nullptr;
}

} // namespace

TEST(IRMotionRuntime, CarrierMoveCoversBlockWindow) {
    auto doc = compileTestDocument();
    ASSERT_FALSE(doc.blocks.empty());
    const auto& block = doc.blocks.front();

    TrapQ tq;
    irAppendCarrier(tq, 5.0, block, 10., 10., 0.2, 1., 1., 1.);
    // Sentinels + a null move filling the gap before t=5 + the carrier.
    const TrapqMove* carrier = nullptr;
    for (const auto& m : tq.moves())
        if (m.printTime == 5.0)
            carrier = &m;
    ASSERT_NE(carrier, nullptr);
    EXPECT_DOUBLE_EQ(carrier->moveT, block.duration);
    // axesR nonzero on all axes → active
    EXPECT_NE(carrier->axesR.x, 0.);
    EXPECT_NE(carrier->axesR.y, 0.);
    EXPECT_NE(carrier->axesR.z, 0.);
}

TEST(IRMotionRuntime, XAxisStepsTrackIRPosition) {
    auto doc = compileTestDocument();
    ASSERT_FALSE(doc.blocks.empty());
    const auto& block = doc.blocks.front();
    const IrChannelStream* xStream = findChannel(block, 0);
    ASSERT_NE(xStream, nullptr);

    // Toolhead trapq with one carrier for block 0 scheduled at t=0.
    TrapQ tq;
    irAppendCarrier(tq, 0., block, 10., 10., 0.2, 1., 1., 1.);

    std::deque<QueuedStepMessage> mq;
    StepCompress sc{&mq};
    sc.fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
    sc.setTime(0., kFreq);

    StepperKinematics* skX = irStepperAlloc(*xStream, 0., 'x');
    ASSERT_NE(skX, nullptr);
    itersolveSetTrapq(*skX, &tq, kStepDistMm);
    irStepperInitPosition(*skX);

    ASSERT_EQ(itersolveGenerateSteps(*skX, sc, block.duration), 0);
    ASSERT_EQ(sc.flush(UINT64_MAX), 0);

    // Reconstruct X position from steps and compare against the IR
    // channel at the same absolute times. extractOld returns history
    // newest-first, so iterate in reverse (oldest → newest).
    PullHistorySteps hist[256];
    const int n = sc.extractOld(hist, 256, 0, UINT64_MAX);
    ASSERT_GE(n, 1);
    double maxErr = 0.;
    double pos0 = irEvaluatePosition(xStream->knots, 0.0);
    double cum = 0.;
    for (int i = n - 1; i >= 0; --i) {
        cum += hist[i].stepCount;
        const double tEnd = hist[i].lastClock / kFreq;
        const double reconstructed = pos0 + cum * kStepDistMm;
        const double expected = irEvaluatePosition(xStream->knots, tEnd);
        maxErr = std::max(maxErr, std::fabs(reconstructed - expected));
    }
    // Step quantization is half a step (0.025mm); allow slack.
    EXPECT_LT(maxErr, 0.03) << "max position error " << maxErr;

    irStepperFree(skX);
}

TEST(IRMotionRuntime, EChannelStepsTrackExtrusion) {
    auto doc = compileTestDocument();
    ASSERT_FALSE(doc.blocks.empty());
    const auto& block = doc.blocks.front();
    // Channel 3 = E0_raw.
    const IrChannelStream* eStream = findChannel(block, 3);
    ASSERT_NE(eStream, nullptr);

    // Extruder trapq: E distance in X fields.
    TrapQ tq;
    irAppendCarrier(tq, 0., block,
                    irEvaluatePosition(eStream->knots, 0.0), 0., 0.,
                    1., 0., 0.);

    std::deque<QueuedStepMessage> mq;
    StepCompress sc{&mq};
    sc.fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
    sc.setTime(0., kFreq);

    StepperKinematics* skE = irStepperAlloc(*eStream, 0., 'e');
    ASSERT_NE(skE, nullptr);
    EXPECT_EQ(skE->activeFlags, kAfX);
    itersolveSetTrapq(*skE, &tq, kStepDistMm);
    irStepperInitPosition(*skE);

    ASSERT_EQ(itersolveGenerateSteps(*skE, sc, block.duration), 0);
    ASSERT_EQ(sc.flush(UINT64_MAX), 0);

    PullHistorySteps hist[256];
    const int n = sc.extractOld(hist, 256, 0., UINT64_MAX);
    ASSERT_GE(n, 1);
    // Total extrusion in block 0 must produce steps matching the E
    // channel's total displacement.
    double totalSteps = 0.;
    for (int i = 0; i < n; ++i)
        totalSteps += hist[i].stepCount;
    const double eStart = irEvaluatePosition(eStream->knots, 0.0);
    const double eEnd = irEvaluatePosition(eStream->knots, block.duration);
    const double expectedSteps = (eEnd - eStart) / kStepDistMm;
    EXPECT_NEAR(totalSteps, expectedSteps, 3.0)
        << "E steps " << totalSteps << " vs expected " << expectedSteps;

    irStepperFree(skE);
}

TEST(IRMotionRuntime, MultiWindowBlocksChainThroughSeparateCarriers) {
    auto doc = compileTestDocument();
    ASSERT_GE(doc.blocks.size(), 2u);

    // Schedule block 0 at t=0 and block 1 at t=dur0 — the runtime must
    // handle the seam: block 1's IRStepperContext has its own start time.
    const auto& b0 = doc.blocks[0];
    const auto& b1 = doc.blocks[1];
    const double t0 = b0.duration;

    TrapQ tq;
    irAppendCarrier(tq, 0., b0, 10., 10., 0.2, 1., 1., 1.);
    irAppendCarrier(tq, t0, b1, 10., 10., 0.2, 1., 1., 1.);

    const IrChannelStream* x0 = findChannel(b0, 0);
    const IrChannelStream* x1 = findChannel(b1, 0);
    ASSERT_NE(x0, nullptr);
    ASSERT_NE(x1, nullptr);

    std::deque<QueuedStepMessage> mq;
    StepCompress sc{&mq};
    sc.fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
    sc.setTime(0., kFreq);

    StepperKinematics* skX = irStepperAlloc(*x1, t0, 'x');
    itersolveSetTrapq(*skX, &tq, kStepDistMm);
    irStepperInitPosition(*skX);
    // commandedPos = block-1-local start position.
    EXPECT_DOUBLE_EQ(skX->commandedPos,
                     irEvaluatePosition(x1->knots, 0.0));

    ASSERT_EQ(itersolveGenerateSteps(*skX, sc, t0 + b1.duration), 0);
    ASSERT_EQ(sc.flush(UINT64_MAX), 0);

    // All generated steps must fall within block 1's time window —
    // the callback must not leak block-0 positions into block 1.
    PullHistorySteps hist[256];
    const int n = sc.extractOld(hist, 256, 0., UINT64_MAX);
    ASSERT_GE(n, 1);
    for (int i = 0; i < n; ++i) {
        const double stepEnd = hist[i].lastClock / kFreq;
        EXPECT_GE(stepEnd, t0 - 1e-9) << "step before block 1";
        EXPECT_LE(stepEnd, t0 + b1.duration + 1e-9)
            << "step after block 1";
    }
    irStepperFree(skX);
}

TEST(IRMotionRuntime, IrStepperAllocRejectsUnknownAxis) {
    auto doc = compileTestDocument();
    ASSERT_FALSE(doc.blocks.empty());
    const IrChannelStream* x = findChannel(doc.blocks.front(), 0);
    ASSERT_NE(x, nullptr);
    EXPECT_EQ(irStepperAlloc(*x, 0., 'w'), nullptr);
}

// ---------------------------------------------------------------------------
// IRMotionRouter: dispatch coexistence — IR carriers and native trapezoid
// moves sharing one trapq through the stock itersolve pipeline.
// ---------------------------------------------------------------------------

namespace {

/// Steps generated within [t0, t1] seconds (clock domain).
int stepsInWindow(StepCompress& sc, double t0, double t1) {
    PullHistorySteps hist[512];
    int total = 0;
    const uint64_t c0 = static_cast<uint64_t>(t0 * kFreq);
    const uint64_t c1 = static_cast<uint64_t>(t1 * kFreq);
    // history_ is newest-first; scan all and filter by clock overlap.
    const int n = sc.extractOld(hist, 512, 0, UINT64_MAX);
    for (int i = 0; i < n; ++i)
        if (hist[i].lastClock > c0 && hist[i].firstClock < c1)
            total += std::abs(hist[i].stepCount);
    return total;
}

} // namespace

TEST(IRMotionDispatch, NativeMoveBetweenIRBlocks) {
    auto doc = compileTestDocument();
    ASSERT_GE(doc.blocks.size(), 2u);
    const auto& b0 = doc.blocks[0];
    const auto& b1 = doc.blocks[1];

    IRMotionRouter router;
    router.setDocument(doc);

    // Stock kinematics for X/Y/Z + the extruder stepper kinematics.
    auto* skX = cartesianStepperAlloc('x');
    auto* skY = cartesianStepperAlloc('y');
    auto* skZ = cartesianStepperAlloc('z');
    auto* skE = extruderStepperAlloc();
    ASSERT_NE(skX, nullptr);
    ASSERT_TRUE(router.attachStepper(*skX, false));
    ASSERT_TRUE(router.attachStepper(*skY, false));
    ASSERT_TRUE(router.attachStepper(*skZ, false));
    ASSERT_TRUE(router.attachStepper(*skE, true));
    ASSERT_EQ(router.attachedStepperCount(), 4u);

    TrapQ tq, etq;
    const double tNative = 0.4;  // native move duration between blocks
    ASSERT_TRUE(router.scheduleBlock(b0.id, 0., tq, &etq));

    std::deque<QueuedStepMessage> mq;
    StepCompress scX{&mq}, scY{&mq}, scZ{&mq}, scE{&mq};
    for (auto* sc : {&scX, &scY, &scZ, &scE}) {
        sc->fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
        sc->setTime(0., kFreq);
    }
    const double nativeStart = b0.duration;
    const double nativeEnd = nativeStart + tNative;
    const double end = nativeEnd + b1.duration;
    itersolveSetTrapq(*skX, &tq, kStepDistMm);
    itersolveSetTrapq(*skY, &tq, kStepDistMm);
    itersolveSetTrapq(*skZ, &tq, kStepDistMm);
    itersolveSetTrapq(*skE, &etq, kStepDistMm);

    // Stream steps the way the firmware does: generate up to each
    // stage boundary before appending the next trapq entries.
    auto generate = [&](double flushTime) {
        itersolveGenerateSteps(*skX, scX, flushTime);
        itersolveGenerateSteps(*skY, scY, flushTime);
        itersolveGenerateSteps(*skZ, scZ, flushTime);
        itersolveGenerateSteps(*skE, scE, flushTime);
    };

    generate(nativeStart);  // block 0 only

    // A native trapezoid move on the SAME toolhead trapq between the
    // blocks — e.g. a host-side adjustment move. It must step through
    // the delegated stock callback while the IR carriers dispatch.
    {
        // End position of block 0 (chord approx is fine for trapezoid).
        auto chanPos = [&](const IrBlock& blk, const char* name, double t) {
            for (const auto& s : blk.streams) {
                if (s.channelIndex < doc.channels.size()
                    && doc.channels[s.channelIndex].name == name)
                    return irEvaluatePosition(s.knots, t);
            }
            return 0.;
        };
        const double ex = chanPos(b0, "X", b0.duration);
        const double ey = chanPos(b0, "Y", b0.duration);
        const double ez = chanPos(b0, "Z", b0.duration);
        // A real displacement: +2 mm in X. The IR block assumes it
        // resumes where block 0 ended, so the executor must resync the
        // cartesian frame offset — exactly what IrTexec does per TEXEC.
        const double v = 2.0 / tNative;  // mm/s
        tq.append(nativeStart, 0., tNative, 0.,
                  ex, ey, ez, 1., 0., 0., v, v, 0.);
        tq.checkSentinels();
    }
    generate(nativeEnd);  // + native move

    // Resync: shift the IR frame by the native displacement so block 1
    // picks up where the toolhead actually is.
    router.setCartesianOffset(2., 0., 0.);
    ASSERT_TRUE(router.scheduleBlock(b1.id, nativeEnd, tq, &etq));
    generate(end);  // + block 1
    scX.flush(UINT64_MAX);
    scY.flush(UINT64_MAX);
    scZ.flush(UINT64_MAX);
    scE.flush(UINT64_MAX);

    // Steps must appear in all three windows: block0, the native move,
    // and block1 — proving dispatch and delegation coexist.
    EXPECT_GT(stepsInWindow(scX, 0., b0.duration), 0) << "block0";
    EXPECT_GT(stepsInWindow(scX, nativeStart, nativeEnd), 0)
        << "native move";
    EXPECT_GT(stepsInWindow(scX, nativeEnd, end), 0) << "block1";

    // X ends at the IR block-1 end position plus the resynced offset.
    double expectedX = 2.;
    for (const auto& s : b1.streams)
        if (s.channelIndex < doc.channels.size()
            && doc.channels[s.channelIndex].name == "X")
            expectedX += irEvaluatePosition(s.knots, b1.duration);
    EXPECT_NEAR(itersolveGetCommandedPos(*skX), expectedX, 0.05)
        << "final X " << itersolveGetCommandedPos(*skX)
        << " vs IR " << expectedX;

    // Extruder: relative-mode displacement = sum of block E deltas on
    // the channel the router selects (E0_pa preferred over E0_raw).
    std::uint32_t eIdx = 0;
    for (std::uint32_t i = 0; i < doc.channels.size(); ++i)
        if (doc.channels[i].name == "E0_pa")
            eIdx = i;
    double eDelta = 0.;
    for (const IrBlock* b : {&b0, &b1})
        for (const auto& s : b->streams)
            if (s.channelIndex == eIdx)
                eDelta += irEvaluatePosition(s.knots, b->duration)
                        - irEvaluatePosition(s.knots, 0.0);
    PullHistorySteps histE[512];
    const int nE = scE.extractOld(histE, 512, 0, UINT64_MAX);
    double eSteps = 0.;
    for (int i = 0; i < nE; ++i)
        eSteps += histE[i].stepCount;
    EXPECT_NEAR(eSteps, eDelta / kStepDistMm, 4.0)
        << "E steps " << eSteps << " vs " << eDelta / kStepDistMm;

    cartesianStepperFree(skX);
    cartesianStepperFree(skY);
    cartesianStepperFree(skZ);
    extruderStepperFree(skE);
    router.detachAll();
}

TEST(IRMotionDispatch, AttachRejectsUnsupportedKinematics) {
    auto doc = compileTestDocument();
    IRMotionRouter router;
    router.setDocument(doc);

    // A bare StepperKinematics with no cartProj (e.g. delta FK) is
    // refused for XYZ attachment.
    StepperKinematics bare;
    auto* tmp = cartesianStepperAlloc('x');
    bare.calcPositionCb = tmp->calcPositionCb;
    cartesianStepperFree(tmp);
    // cartProj stays {0,0,0} → unsupported.
    EXPECT_FALSE(router.attachStepper(bare, false));

    // The same steppers attach fine as extruder (cartProj all zero is
    // exactly what the E channel requires).
    EXPECT_TRUE(router.attachStepper(bare, true));
    router.detachAll();
}
