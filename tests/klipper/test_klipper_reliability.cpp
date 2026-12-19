/**
 * @file test_klipper_reliability.cpp
 * @brief Tests for the reliability layer: SerialQueue, RtoEstimator.
 */

#include <gtest/gtest.h>
#include "tether/klipper/reliability/SerialQueue.hpp"
#include "tether/klipper/reliability/RtoEstimator.hpp"
#include "tether/klipper/reliability/SequenceCounter.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/klipper/protocol/MessageBlock.hpp"

#include <chrono>
#include <thread>

using namespace tether::klipper::reliability;
using namespace tether::klipper::transport;
using namespace tether::klipper::protocol;

TEST(KlipperSequenceCounter, Wraps16) {
    SequenceCounter sc(15);
    EXPECT_EQ(sc.value(), 15u);
    sc.advance();
    EXPECT_EQ(sc.value(), 0u);
    sc.advance();
    EXPECT_EQ(sc.value(), 1u);
}

TEST(KlipperSequenceCounter, Pending) {
    EXPECT_EQ(SequenceCounter::pending(5, 3), 2u);
    EXPECT_EQ(SequenceCounter::pending(0, 15), 1u);
    EXPECT_EQ(SequenceCounter::pending(3, 3), 0u);
}

TEST(KlipperRtoEstimator, FirstSample) {
    RtoEstimator est;
    EXPECT_GT(est.rto(), 0);
    est.update(0.1);
    EXPECT_GT(est.srtt(), 0);
    EXPECT_GE(est.rto(), 0.025);
}

TEST(KlipperRtoEstimator, Convergence) {
    RtoEstimator est;
    for (int i = 0; i < 10; ++i) est.update(0.05);
    EXPECT_NEAR(est.srtt(), 0.05, 0.01);
}

TEST(KlipperSerialQueue, SendAndAck) {
    LoopbackTransportPair pair;
    auto& host = pair.hostEnd();
    auto& dev = pair.deviceEnd();
    SerialQueue sq(host);
    std::vector<uint8_t> content = {0x01, 0x02};
    auto seq = sq.send(content);
    ASSERT_TRUE(seq.has_value());
    EXPECT_EQ(*seq, 0u);
    EXPECT_EQ(sq.pendingCount(), 1u);
    // Device reads and sends ack.
    auto rd = dev.readAll();
    auto pb = parseBlock(rd);
    ASSERT_EQ(pb.status, BlockParseStatus::Ok);
    auto ack = buildAckBlock((pb.block.sequence + 1) & 0x0F); // next-expected
    dev.write(ack);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    auto ackRd = host.readAll();
    auto ackPb = parseBlock(ackRd);
    sq.processAck(ackPb.block);
    EXPECT_EQ(sq.pendingCount(), 0u);
}

TEST(KlipperSerialQueue, WindowFull) {
    LoopbackTransportPair pair;
    auto& host = pair.hostEnd();
    SerialQueue sq(host, 2); // window of 2
    std::vector<uint8_t> content = {0x01};
    EXPECT_TRUE(sq.send(content).has_value());
    EXPECT_TRUE(sq.send(content).has_value());
    EXPECT_FALSE(sq.send(content).has_value()); // window full
}

TEST(KlipperSerialQueue, CanWireTimeModel) {
    // Upstream calculate_bittime, SQT_CAN: bits = bytes*8 +
    // ceil(bytes/8)*47 - 4, seconds = bits / CANBUS_FREQUENCY.
    LoopbackTransportPair pair;
    auto& host = pair.hostEnd();
    SerialQueue sq(host);
    // No wire frequency -> zero estimate (UART default unchanged).
    EXPECT_DOUBLE_EQ(sq.txSeconds(64), 0.0);
    sq.setWireFrequency(1000000.0, true);
    // 8 bytes -> 1 pkt: (64 + 47 - 4) / 1e6 = 107e-6 s
    EXPECT_DOUBLE_EQ(sq.txSeconds(8), 107e-6);
    // 9 bytes -> 2 pkts: (72 + 94 - 4) / 1e6 = 162e-6 s
    EXPECT_DOUBLE_EQ(sq.txSeconds(9), 162e-6);
    // UART model: 10 bits/byte at baud.
    sq.setWireFrequency(250000.0, false);
    EXPECT_DOUBLE_EQ(sq.txSeconds(100), 100.0 * 10.0 / 250000.0);
}
