/**
 * @file test_klipper_posdrive.cpp
 * @brief Tests for the posdrive object and device command handlers.
 *
 * Covers the MetexonKlipper posdrive protocol (direct position +
 * velocity feedforward setpoints):
 *   config_posdrive / queue_posdrive / reset_posdrive_clock /
 *   posdrive_get_position / posdrive_get_queue
 */

#include <gtest/gtest.h>
#include "tether/klipper/objects/Posdrive.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/klippy/KlippyHost.hpp"

#include <memory>
#include <vector>

using namespace tether::klipper;

namespace {

// Host-side varint encoding helpers mirroring klippy/chelper/poscompress.c.
void encodeUvarint(std::vector<uint8_t>& out, uint32_t v) {
    for (;;) {
        uint8_t b = v & 0x7f;
        v >>= 7;
        if (v) {
            out.push_back(b | 0x80);
        } else {
            out.push_back(b);
            return;
        }
    }
}

void encodeSvarint(std::vector<uint8_t>& out, int64_t v) {
    uint64_t z = (static_cast<uint64_t>(v) << 1) ^ static_cast<uint64_t>(v >> 63);
    for (;;) {
        uint8_t b = z & 0x7f;
        z >>= 7;
        if (z) {
            out.push_back(b | 0x80);
        } else {
            out.push_back(b);
            return;
        }
    }
}

/**@brief Encode one segment record (dt, dpos, velQ16) into the batch data. */
void encodeRecord(std::vector<uint8_t>& out, uint32_t dt, int64_t dpos, int64_t velQ16) {
    encodeUvarint(out, dt);
    encodeSvarint(out, dpos);
    encodeSvarint(out, velQ16);
}

constexpr uint32_t kFreq = 50000000; // 50 MHz test clock

} // namespace

// ---------------------------------------------------------------------------
// Pure object tests
// ---------------------------------------------------------------------------

TEST(PosdriveObjectTest, SegmentChainingAccumulates64BitPositions) {
    objects::Posdrive pd(3);
    pd.setUnderrunTicks(kFreq); // 1s

    pd.resetAnchor(1000, 5000);

    // Two batches; positions must chain across batch boundaries.
    objects::PosdriveBatch b1;
    b1.count = 2;
    b1.firstClock = 51000; // absolute: anchor clock 1000 + dt 50000
    encodeRecord(b1.data, 50000, 100, 100ll << 16);   // 1ms, +100 units
    encodeRecord(b1.data, 50000, 100, 100ll << 16);
    ASSERT_TRUE(pd.enqueueBatch(b1));

    objects::PosdriveBatch b2;
    b2.count = 1;
    b2.firstClock = 151000; // absolute: continues where b1 ended (101000) + dt
    encodeRecord(b2.data, 50000, -50, -(50ll << 16));
    ASSERT_TRUE(pd.enqueueBatch(b2));

    // Advance past all endpoints: 1ms per segment at 50MHz = 50000 ticks.
    pd.tick(1000 + 50000 + 1);
    EXPECT_EQ(pd.interpolatedPosition(1000 + 50000 + 1), 5100);
    pd.tick(1000 + 100000 + 1);
    EXPECT_EQ(pd.interpolatedPosition(1000 + 100000 + 1), 5200);
    pd.tick(1000 + 150000 + 1);
    // Third segment consumed: back to 5150.
    EXPECT_EQ(pd.interpolatedPosition(1000 + 150000 + 1), 5150);
}

TEST(PosdriveObjectTest, LinearInterpolationWithinSegment) {
    objects::Posdrive pd(1);
    pd.setUnderrunTicks(kFreq);
    pd.resetAnchor(0, 0);

    objects::PosdriveBatch b;
    b.count = 1;
    b.firstClock = 500000; // first endpoint at anchor(0) + dt
    // 10ms (500k ticks), +1000 units -> slope 100k units/s
    encodeRecord(b.data, 500000, 1000, 100000ll << 16);
    ASSERT_TRUE(pd.enqueueBatch(b));

    // Consume the segment: tick at the start time first.
    pd.tick(0);
    // Mid-segment: position should be ~half.
    pd.tick(250000);
    EXPECT_EQ(pd.interpolatedPosition(250000), 500);
    // Quarter.
    EXPECT_EQ(pd.interpolatedPosition(125000), 250);
    // At end.
    EXPECT_EQ(pd.interpolatedPosition(500000), 1000);
}

TEST(PosdriveObjectTest, VelocityFeedforwardIsReported) {
    objects::Posdrive pd(1);
    pd.setUnderrunTicks(kFreq);
    pd.resetAnchor(0, 0);

    objects::PosdriveBatch b;
    b.count = 1;
    b.firstClock = 500000;
    encodeRecord(b.data, 500000, 1000, 100000ll << 16);
    ASSERT_TRUE(pd.enqueueBatch(b));
    pd.tick(0);
    EXPECT_EQ(pd.currentVelQ16(), 100000ll << 16);
}

TEST(PosdriveObjectTest, CoastingWithinToleranceAndResume) {
    objects::Posdrive pd(1);
    pd.setUnderrunTicks(kFreq); // 1s tolerance
    pd.resetAnchor(0, 0);

    objects::PosdriveBatch b;
    b.count = 1;
    b.firstClock = 500000;
    encodeRecord(b.data, 500000, 1000, 100000ll << 16);
    ASSERT_TRUE(pd.enqueueBatch(b));
    pd.tick(0);

    // Move past the end of all data: stream underruns.
    pd.tick(500000 + 1);
    EXPECT_TRUE(pd.coasting());
    EXPECT_FALSE(pd.underrunError());

    // Coasting extrapolates with the last slope: 0.1s past end at
    // 100k units/s -> +10000 units beyond 1000.
    int64_t coastPos = pd.interpolatedPosition(500000 + 5000000);
    EXPECT_EQ(coastPos, 1000 + (1000ll * 5000000) / 500000);

    // New data arrives within the tolerance window: stream resumes.
    objects::PosdriveBatch b2;
    b2.count = 1;
    b2.firstClock = 1000000; // continues at 500000 + dt
    encodeRecord(b2.data, 500000, 500, 50000ll << 16);
    ASSERT_TRUE(pd.enqueueBatch(b2));
    pd.tick(500000 + 2);
    EXPECT_FALSE(pd.coasting());
    EXPECT_FALSE(pd.underrunError());
}

TEST(PosdriveObjectTest, UnderrunErrorBeyondTolerance) {
    objects::Posdrive pd(1);
    pd.setUnderrunTicks(kFreq / 10); // 0.1s tolerance
    pd.resetAnchor(0, 0);

    objects::PosdriveBatch b;
    b.count = 1;
    b.firstClock = 500000;
    encodeRecord(b.data, 500000, 1000, 100000ll << 16);
    ASSERT_TRUE(pd.enqueueBatch(b));
    pd.tick(0);

    bool errorFired = false;
    pd.setErrorCallback([&errorFired](uint8_t) { errorFired = true; });

    // 0.2s past the last endpoint: beyond the 0.1s tolerance.
    pd.tick(500000 + kFreq / 5);
    EXPECT_TRUE(pd.underrunError());
    EXPECT_TRUE(errorFired);
}

TEST(PosdriveObjectTest, QueueReportingTracksLastEndpoint) {
    objects::Posdrive pd(1);
    pd.setUnderrunTicks(kFreq);
    pd.resetAnchor(0, 0);

    objects::PosdriveBatch b;
    b.count = 2;
    b.firstClock = 50000;
    encodeRecord(b.data, 50000, 100, 0);
    encodeRecord(b.data, 50000, 100, 0);
    ASSERT_TRUE(pd.enqueueBatch(b));
    EXPECT_EQ(pd.pendingBatches(), 1u);

    pd.tick(1); // consume first record
    EXPECT_EQ(pd.lastEndClock(), 50000u);
    EXPECT_EQ(pd.lastEndPos(), 100);
    pd.tick(50001); // consume second
    EXPECT_EQ(pd.lastEndClock(), 100000u);
    EXPECT_EQ(pd.lastEndPos(), 200);
    // Batch fully consumed -> released from queue.
    EXPECT_EQ(pd.pendingBatches(), 0u);
}

TEST(PosdriveObjectTest, MalformedBatchDoesNotDesynchronize) {
    objects::Posdrive pd(1);
    pd.setUnderrunTicks(kFreq);
    pd.resetAnchor(0, 42);

    objects::PosdriveBatch b;
    b.count = 3;
    b.data = {0xff, 0xff}; // truncated varints
    ASSERT_TRUE(pd.enqueueBatch(b));
    pd.tick(100);
    // Anchor position survives; no crash, no garbage segments.
    EXPECT_EQ(pd.interpolatedPosition(100), 42);
}

// ---------------------------------------------------------------------------
// Device-level tests over loopback transport
// ---------------------------------------------------------------------------

class PosdriveDeviceTest : public ::testing::Test {
protected:
    void SetUp() override {
        config::KlipperConfig cfg;
        config::withStandardCommands(cfg, kFreq);
        config::withPosdriveCommands(cfg);
        dict_ = cfg.build();

        hostToDev_ = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        devToHost_ = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
        hostT_ = std::make_shared<transport::LoopbackTransport>();
        devT_ = std::make_shared<transport::LoopbackTransport>();
        hostT_->wire(hostToDev_, devToHost_);
        devT_->wire(devToHost_, hostToDev_);
        hostT_->open();
        devT_->open();

        device::KlipperDeviceConfig dcfg;
        dcfg.clockFreqHz = kFreq;
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_, dcfg);
        dev_->start();
        dev_->enablePosdriveMotion();

        host_ = std::make_shared<klippy::KlippyHost>(hostT_);
        host_->connect();
        ASSERT_TRUE(host_->downloadDictionary([this](){ dev_->pump(); }));
    }

    void pumpBoth(int n = 50) {
        for (int i = 0; i < n; ++i) { dev_->pump(); host_->pump(); }
    }

    protocol::DataDictionary dict_;
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> hostToDev_, devToHost_;
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<device::KlipperDevice> dev_;
    std::shared_ptr<klippy::KlippyHost> host_;
};

TEST_F(PosdriveDeviceTest, DictionaryContainsPosdriveCommands) {
    EXPECT_TRUE(dict_.lookupCommand("config_posdrive oid=%c underrun_ticks=%u").has_value());
    EXPECT_TRUE(dict_.lookupCommand("queue_posdrive oid=%c clock=%u count=%c data=%*s").has_value());
    EXPECT_TRUE(dict_.lookupCommand("reset_posdrive_clock oid=%c clock=%u pos=%i").has_value());
    EXPECT_TRUE(dict_.lookupCommand("posdrive_get_position oid=%c").has_value());
    EXPECT_TRUE(dict_.lookupCommand("posdrive_get_queue oid=%c").has_value());
    EXPECT_TRUE(dict_.lookupResponse("posdrive_position oid=%c pos=%i").has_value());
    EXPECT_TRUE(dict_.lookupResponse("posdrive_queue oid=%c last_clock=%u pos=%i count=%c").has_value());
}

TEST_F(PosdriveDeviceTest, ConfigQueueAndPositionFlow) {
    // configure oid 5 with 1s underrun tolerance
    ASSERT_TRUE(host_->sendCommand("config_posdrive oid=%c underrun_ticks=%u",
        {protocol::ParamValue{5}, protocol::ParamValue{static_cast<int32_t>(kFreq)}}));
    pumpBoth();
    ASSERT_EQ(dev_->posdrives().count(5u), 1u);
    EXPECT_EQ(dev_->posdrives().at(5)->underrunTicks(), kFreq);

    // reset anchor at clock=0 pos=1000
    ASSERT_TRUE(host_->sendCommand("reset_posdrive_clock oid=%c clock=%u pos=%i",
        {protocol::ParamValue{5}, protocol::ParamValue{0}, protocol::ParamValue{1000}}));
    pumpBoth();

    // queue one batch: 1 segment of +500 units over 10ms
    std::vector<uint8_t> data;
    encodeRecord(data, 500000, 500, 50000ll << 16);
    protocol::ParamValue dataParam;
    dataParam.bytes = data;
    dataParam.isInteger = false;
    ASSERT_TRUE(host_->sendCommand("queue_posdrive oid=%c clock=%u count=%c data=%*s",
        {protocol::ParamValue{5}, protocol::ParamValue{550000}, // absolute: anchor 50000 + dt 500000
         protocol::ParamValue{1}, dataParam}));
    pumpBoth();

    // Anchor: clock=0 resolved to now + freq/1000 ticks (50000 ticks).
    // Advance clock well past the first endpoint.
    dev_->advanceClock(50000 + 500000 + 10);
    dev_->tickPosdrives();
    auto& pd = dev_->posdrives().at(5);
    EXPECT_EQ(pd->interpolatedPosition(dev_->clock().ticks32()), 1500);
}

TEST_F(PosdriveDeviceTest, UnderrunSetsDeviceShutdown) {
    ASSERT_TRUE(host_->sendCommand("config_posdrive oid=%c underrun_ticks=%u",
        {protocol::ParamValue{2}, protocol::ParamValue{static_cast<int32_t>(kFreq / 10)}}));
    pumpBoth();
    ASSERT_TRUE(host_->sendCommand("reset_posdrive_clock oid=%c clock=%u pos=%i",
        {protocol::ParamValue{2}, protocol::ParamValue{0}, protocol::ParamValue{0}}));
    pumpBoth();

    std::vector<uint8_t> data;
    encodeRecord(data, 500000, 500, 50000ll << 16);
    protocol::ParamValue dataParam;
    dataParam.bytes = data;
    dataParam.isInteger = false;
    ASSERT_TRUE(host_->sendCommand("queue_posdrive oid=%c clock=%u count=%c data=%*s",
        {protocol::ParamValue{2}, protocol::ParamValue{500000},
         protocol::ParamValue{1}, dataParam}));
    pumpBoth();

    // Start the stream, then jump far beyond the tolerance window.
    dev_->tickPosdrives();
    dev_->advanceClock(50000 + 500000 + kFreq); // 1s past end with 0.1s tolerance
    dev_->tickPosdrives();
    EXPECT_TRUE(dev_->posdrives().at(2)->underrunError());
    EXPECT_TRUE(dev_->isShutdown());
}
