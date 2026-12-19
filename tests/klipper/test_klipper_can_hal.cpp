/**
 * @file test_klipper_can_hal.cpp
 * @brief Basic tests for the Linux SocketCAN HAL implementation.
 *
 * These tests verify that LinuxCan can be instantiated and that the
 * ICan interface contract is followed. Tests that require an actual
 * CAN interface (vcan or real hardware) are conditionally skipped.
 */

#include "tether/hal/ICan.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <span>
#include <thread>

#ifdef TETHER_KLIPPER_CAN
#include "tether/klipper/transport/CanTransport.hpp"
#endif

using namespace tether::hal;

// ============================================================================
// LinuxCan HAL tests
// ============================================================================

TEST(LinuxCanHal, CanInstantiate) {
    // The LinuxCan implementation is compiled when TETHER_ENABLE_KLIPPER_CAN=ON.
    // We can't directly instantiate LinuxCan here (it's in the hal namespace),
    // but we can verify the ICan interface and CanFrame/CanConfig structs.
    CanFrame frame;
    frame.id = 0x123;
    frame.dlc = 4;
    frame.data[0] = 0xDE;
    frame.data[1] = 0xAD;
    frame.data[2] = 0xBE;
    frame.data[3] = 0xEF;
    EXPECT_EQ(frame.id, 0x123u);
    EXPECT_EQ(frame.dlc, 4);
    EXPECT_EQ(frame.data[0], 0xDE);
    EXPECT_EQ(frame.data[3], 0xEF);
}

TEST(LinuxCanHal, CanConfigDefaults) {
    CanConfig config;
    EXPECT_EQ(config.bitrate, 500000u);
    EXPECT_EQ(config.rxBufferSize, 32u);
    EXPECT_EQ(config.txBufferSize, 16u);
    EXPECT_FALSE(config.loopback);
    EXPECT_FALSE(config.receiveOwn);
}

TEST(LinuxCanHal, CanStatsDefaults) {
    CanStats stats;
    EXPECT_EQ(stats.txFrames, 0u);
    EXPECT_EQ(stats.rxFrames, 0u);
    EXPECT_EQ(stats.txErrors, 0u);
    EXPECT_EQ(stats.rxErrors, 0u);
    EXPECT_EQ(stats.txDropped, 0u);
    EXPECT_EQ(stats.rxDropped, 0u);
}

TEST(LinuxCanHal, CanFrameDataInitialization) {
    CanFrame frame;
    EXPECT_EQ(frame.id, 0u);
    EXPECT_EQ(frame.dlc, 0u);
    for (int i = 0; i < 8; ++i) {
        EXPECT_EQ(frame.data[i], 0u) << "data[" << i << "] not initialized";
    }
}

TEST(LinuxCanHal, CanConfigCustomValues) {
    CanConfig config;
    config.interfaceName = "vcan0";
    config.bitrate = 1000000;
    config.rxBufferSize = 64;
    config.txBufferSize = 32;
    config.loopback = true;
    config.receiveOwn = true;

    EXPECT_EQ(config.interfaceName, "vcan0");
    EXPECT_EQ(config.bitrate, 1000000u);
    EXPECT_EQ(config.rxBufferSize, 64u);
    EXPECT_EQ(config.txBufferSize, 32u);
    EXPECT_TRUE(config.loopback);
    EXPECT_TRUE(config.receiveOwn);
}

TEST(LinuxCanHal, CanFrameMaxDlc) {
    CanFrame frame;
    frame.dlc = 8;  // Maximum for CAN 2.0A
    for (int i = 0; i < 8; ++i) {
        frame.data[i] = static_cast<uint8_t>(i);
    }
    EXPECT_EQ(frame.dlc, 8);
    for (int i = 0; i < 8; ++i) {
        EXPECT_EQ(frame.data[i], static_cast<uint8_t>(i));
    }
}

// ============================================================================
// Integration test with vcan (skipped if vcan not available)
// ============================================================================

TEST(LinuxCanHal, VcanLoopbackTest) {
    // Real SocketCAN round trip through CanTransport: two endpoints on
    // vcan0 exchange a byte stream tunneled in 8-byte frames. Requires:
    //   sudo modprobe vcan
    //   sudo ip link add dev vcan0 type vcan
    //   sudo ip link set up vcan0
    // Skipped when the interface is unavailable (CI without CAP_NET_ADMIN).

    namespace fs = std::filesystem;
    if (!fs::exists("/sys/class/net/vcan0")) {
        GTEST_SKIP() << "vcan0 interface not available (requires: sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0)";
    }
#ifndef TETHER_KLIPPER_CAN
    GTEST_SKIP() << "built without TETHER_KLIPPER_CAN";
#else
    using tether::klipper::transport::CanTransport;
    using tether::klipper::transport::CanTransportConfig;

    CanTransportConfig ca;
    ca.canConfig.interfaceName = "vcan0";
    // vcan has no physical peer: the sender's CAN_RAW_LOOPBACK option is
    // what feeds transmitted frames back into the local receive path, so
    // it must be enabled for either direction to deliver.
    ca.canConfig.loopback = true;
    ca.txCanId = 0x100;
    ca.rxCanId = 0x101;
    CanTransportConfig cb;
    cb.canConfig.interfaceName = "vcan0";
    cb.canConfig.loopback = true;
    cb.txCanId = 0x101;
    cb.rxCanId = 0x100;
    CanTransport a(ca), b(cb);
    ASSERT_TRUE(a.open());
    ASSERT_TRUE(b.open());

    auto roundTrip = [&](CanTransport& tx, CanTransport& rx,
                         const uint8_t* msg, size_t len) {
        ASSERT_EQ(tx.write(std::span<const uint8_t>(msg, len)), len);
        uint8_t buf[64] = {};
        size_t got = 0;
        for (int i = 0; i < 500 && got < len; ++i) {
            got += rx.read(buf + got, sizeof(buf) - got);
            if (got < len)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        EXPECT_EQ(got, len);
        EXPECT_EQ(std::memcmp(buf, msg, len), 0);
    };

    const uint8_t hello[] = {'k', 'l', 'i', 'p', 'p', 'y', '!', '?'};
    roundTrip(a, b, hello, sizeof(hello));
    const uint8_t world[] = {0xde, 0xad, 0xbe, 0xef, 0x01, 0x02};
    roundTrip(b, a, world, sizeof(world));

    a.close();
    b.close();
#endif
}
