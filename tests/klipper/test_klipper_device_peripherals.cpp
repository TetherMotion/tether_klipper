/**
 * @file test_klipper_device_peripherals.cpp
 * @brief Wire-level tests for PeripheralEmu (endstop/ADC/PWM/digital-out/fan).
 *
 * Exercises the upstream firmware command formats (klipper-upstream
 * @ ce7002b, src/{endstop,adccmds,pwmcmds,gpiocmds}.c) through a real
 * KlippyHost <-> KlipperDevice loopback, with PeripheralEmu attached.
 */

#include <gtest/gtest.h>
#include "tether/klipper/transport/LoopbackTransport.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/device/PeripheralEmu.hpp"
#include "tether/klipper/klippy/KlippyHost.hpp"

#include <memory>
#include <vector>

using namespace tether::klipper;

namespace {

protocol::ParamValue ip(int32_t v) {
    protocol::ParamValue p;
    p.integer = v;
    p.isInteger = true;
    return p;
}

} // namespace

class KlipperDevicePeripheralTest : public ::testing::Test {
protected:
    void SetUp() override {
        config::KlipperConfig cfg;
        config::withStandardCommands(cfg, 180000000);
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
        dcfg.clockFreqHz = 180000000;
        dev_ = std::make_unique<device::KlipperDevice>(devT_, dict_, dcfg);
        dev_->start();
        emu_ = std::make_unique<device::PeripheralEmu>(*dev_);

        host_ = std::make_shared<klippy::KlippyHost>(hostT_);
        host_->connect();
        ASSERT_TRUE(host_->downloadDictionary(
            [this]() { pumpDevice(4); }));
    }

    /// Pump device + peripheral emu only (no host).
    void pumpDevice(int n = 1) {
        for (int i = 0; i < n; ++i) {
            dev_->pump();
            emu_->tick(*dev_);
        }
    }

    /// Full round: device, emu, host.
    void pump(int n = 1) {
        for (int i = 0; i < n; ++i) {
            dev_->pump();
            emu_->tick(*dev_);
            host_->pump();
        }
    }

    void send(const std::string& fmt,
              std::vector<protocol::ParamValue> params = {}) {
        ASSERT_TRUE(host_->sendCommand(fmt, params));
        pump(4);
    }

    /// Current device clock as a wire-format uint32 (for clock=%u params).
    uint32_t clock32() const { return dev_->clock().ticks32(); }

    protocol::DataDictionary dict_;
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> hostToDev_, devToHost_;
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<device::KlipperDevice> dev_;
    std::unique_ptr<device::PeripheralEmu> emu_;
    std::shared_ptr<klippy::KlippyHost> host_;
};

// ============================================================================
// Endstop (src/endstop.c)
// ============================================================================

TEST_F(KlipperDevicePeripheralTest, EndstopConfigAndQuery) {
    send("config_endstop oid=%c pin=%c pull_up=%c",
         {ip(3), ip(5), ip(1)});
    EXPECT_TRUE(emu_->endstopConfigured(3));
    // Pulled-up input idles high.
    EXPECT_TRUE(emu_->endstopLevel(3));

    emu_->setEndstopLevel(3, false);
    EXPECT_FALSE(emu_->endstopLevel(3));

    // Wire query: endstop_state pin_value must track the pin.
    int pinValue = -1;
    host_->onResponse(
        "endstop_state oid=%c homing=%c next_clock=%u pin_value=%c",
        [&](const std::vector<protocol::ParamValue>& p) {
            if (p.size() >= 4) pinValue = p[3].integer;
        });
    send("endstop_query_state oid=%c", {ip(3)});
    EXPECT_EQ(pinValue, 0);

    emu_->setEndstopLevel(3, true);
    pinValue = -1;
    send("endstop_query_state oid=%c", {ip(3)});
    EXPECT_EQ(pinValue, 1);
}

// ============================================================================
// Analog in (src/adccmds.c)
// ============================================================================

TEST_F(KlipperDevicePeripheralTest, AnalogConfigAndSingleSampleReport) {
    send("config_analog_in oid=%c pin=%u", {ip(4), ip(12)});
    EXPECT_TRUE(emu_->analogConfigured(4));
    emu_->setAnalogValue(4, 1234);

    std::vector<uint8_t> report;
    uint32_t nextClock = 0;
    host_->onResponse(
        "analog_in_state oid=%c next_clock=%u values=%*s",
        [&](const std::vector<protocol::ParamValue>& p) {
            if (p.size() >= 3) {
                report = p[2].bytes;
                nextClock = static_cast<uint32_t>(p[1].integer);
            }
        });

    // sample_count=1 -> each round emits one uint16 sample; bytes_per_
    // report=2 -> every sample flushes immediately.  rest_ticks=200
    // spaces rounds 200 ticks apart.
    send("query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
         " rest_ticks=%u bytes_per_report=%c min_value=%hu max_value=%hu"
         " range_check_count=%c",
         {ip(4), ip(clock32()), ip(10), ip(1), ip(200), ip(2),
          ip(0), ip(4095), ip(1)});
    // The first round fires at the query clock during send()'s pump.
    ASSERT_GE(emu_->analogReportCount(), 1u);
    ASSERT_EQ(report.size(), 2u);
    EXPECT_EQ(report[0] | (report[1] << 8), 1234);
    EXPECT_NE(nextClock, 0u);

    // Next round 200 ticks later reports the updated ADC value.
    emu_->setAnalogValue(4, 2000);
    dev_->advanceClock(250);
    pump(2);
    EXPECT_GE(emu_->analogReportCount(), 2u);
    ASSERT_EQ(report.size(), 2u);
    EXPECT_EQ(report[0] | (report[1] << 8), 2000);
}

TEST_F(KlipperDevicePeripheralTest, AnalogAccumulatesSampleCount) {
    send("config_analog_in oid=%c pin=%u", {ip(4), ip(12)});
    emu_->setAnalogValue(4, 100);

    std::vector<uint8_t> report;
    host_->onResponse(
        "analog_in_state oid=%c next_clock=%u values=%*s",
        [&](const std::vector<protocol::ParamValue>& p) {
            if (p.size() >= 3) report = p[2].bytes;
        });

    // 4 samples of 100 accumulate to 400 per round; bytes_per_report=8
    // flushes after 4 rounds (8 bytes = 4 samples).
    send("query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
         " rest_ticks=%u bytes_per_report=%c min_value=%hu max_value=%hu"
         " range_check_count=%c",
         {ip(4), ip(clock32()), ip(10), ip(4), ip(100), ip(8),
          ip(0), ip(65535), ip(1)});

    // Rounds at T, T+100, T+200, T+300; each takes ~40 ticks of samples.
    // 400 ticks covers all four rounds.
    dev_->advanceClock(400);
    pump(4);
    ASSERT_GE(emu_->analogReportCount(), 1u);
    ASSERT_EQ(report.size(), 8u);
    for (int i = 0; i < 4; ++i)
        EXPECT_EQ(report[2 * i] | (report[2 * i + 1] << 8), 400);
}

TEST_F(KlipperDevicePeripheralTest, AnalogOutOfRangeShutdown) {
    send("config_analog_in oid=%c pin=%u", {ip(4), ip(12)});
    emu_->setAnalogValue(4, 9999); // above max_value=100

    send("query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c"
         " rest_ticks=%u bytes_per_report=%c min_value=%hu max_value=%hu"
         " range_check_count=%c",
         {ip(4), ip(clock32()), ip(10), ip(1), ip(200), ip(2),
          ip(0), ip(100), ip(1)});
    dev_->advanceClock(50);
    pump(2);
    // range_check_count=1 -> first out-of-range sample shuts down
    // (adccmds.c try_shutdown).
    EXPECT_TRUE(dev_->isShutdown());
}

// ============================================================================
// PWM out (src/pwmcmds.c)
// ============================================================================

TEST_F(KlipperDevicePeripheralTest, PwmConfigAndQueuedUpdate) {
    send("config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu"
         " default_value=%hu max_duration=%u",
         {ip(8), ip(3), ip(1000), ip(0), ip(0), ip(0)});
    uint32_t v = 0;
    ASSERT_TRUE(emu_->pwmValue(8, v));
    EXPECT_EQ(v, 0u);

    // Queue a duty update at a near-future clock.
    const uint32_t clk = clock32() + 1000;
    send("queue_pwm_out oid=%c clock=%u value=%hu",
         {ip(8), ip(clk), ip(500)});
    EXPECT_EQ(v, 0u); // not yet applied

    dev_->advanceClock(2000);
    pump(2);
    ASSERT_TRUE(emu_->pwmValue(8, v));
    EXPECT_EQ(v, 500u);
}

TEST_F(KlipperDevicePeripheralTest, PwmMaxDurationShutdown) {
    send("config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu"
         " default_value=%hu max_duration=%u",
         {ip(8), ip(3), ip(1000), ip(0), ip(0), ip(500)});
    // Non-default value with no follow-up within max_duration ->
    // pwm_end_event shutdown (src/pwmcmds.c).
    send("queue_pwm_out oid=%c clock=%u value=%hu",
         {ip(8), ip(clock32()), ip(500)});
    dev_->advanceClock(100);
    pump(2);
    uint32_t v = 0;
    ASSERT_TRUE(emu_->pwmValue(8, v));
    EXPECT_EQ(v, 500u);
    dev_->advanceClock(1000); // past max_duration
    pump(2);
    EXPECT_TRUE(dev_->isShutdown());
    // DECL_SHUTDOWN: output returns to default_value.
    v = 1;
    ASSERT_TRUE(emu_->pwmValue(8, v));
    EXPECT_EQ(v, 0u);
}

TEST_F(KlipperDevicePeripheralTest, UpdatePwmOutImmediate) {
    send("config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu"
         " default_value=%hu max_duration=%u",
         {ip(8), ip(3), ip(1000), ip(0), ip(0), ip(0)});
    send("update_pwm_out oid=%c value=%hu", {ip(8), ip(777)});
    uint32_t v = 0;
    ASSERT_TRUE(emu_->pwmValue(8, v));
    EXPECT_EQ(v, 777u);
}

// ============================================================================
// Digital out / soft PWM (src/gpiocmds.c)
// ============================================================================

TEST_F(KlipperDevicePeripheralTest, DigitalOutUpdate) {
    send("config_digital_out oid=%c pin=%u value=%c default_value=%c"
         " max_duration=%u",
         {ip(11), ip(4), ip(0), ip(0), ip(0)});
    uint32_t v = 1;
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 0u);

    send("update_digital_out oid=%c value=%c", {ip(11), ip(1)});
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 1u);
}

TEST_F(KlipperDevicePeripheralTest, DigitalOutSoftPwmToggles) {
    send("config_digital_out oid=%c pin=%u value=%c default_value=%c"
         " max_duration=%u",
         {ip(11), ip(4), ip(0), ip(0), ip(0)});
    send("set_digital_out_pwm_cycle oid=%c cycle_ticks=%u",
         {ip(11), ip(1000)});
    // on_ticks=250 of 1000 -> 25% duty: ON for 250, OFF for 750, repeat.
    send("queue_digital_out oid=%c clock=%u on_ticks=%u",
         {ip(11), ip(clock32()), ip(250)});
    uint32_t v = 0;
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 1u); // starts ON at load

    dev_->advanceClock(300); // past first on-phase (edge at +250)
    pump(2);
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 0u); // toggled off

    dev_->advanceClock(800); // past next on-edge at +1000
    pump(2);
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 1u);
}

TEST_F(KlipperDevicePeripheralTest, DigitalOutMaxDurationShutdown) {
    send("config_digital_out oid=%c pin=%u value=%c default_value=%c"
         " max_duration=%u",
         {ip(11), ip(4), ip(0), ip(0), ip(400)});
    // Static ON (on_ticks >= cycle) != default(0) -> safety deadline.
    send("queue_digital_out oid=%c clock=%u on_ticks=%u",
         {ip(11), ip(clock32()), ip(1000)});
    dev_->advanceClock(100);
    pump(2);
    uint32_t v = 0;
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 1u);
    dev_->advanceClock(1000); // past max_duration
    pump(2);
    EXPECT_TRUE(dev_->isShutdown());
    // DECL_SHUTDOWN digital_out_shutdown: back to default.
    ASSERT_TRUE(emu_->digitalValue(11, v));
    EXPECT_EQ(v, 0u);
}

// ============================================================================
// Fan (Tether extension commands)
// ============================================================================

TEST_F(KlipperDevicePeripheralTest, FanConfigAndSpeed) {
    send("config_fan oid=%c pin=%u", {ip(9), ip(6)});
    send("set_fan_speed oid=%c speed=%hu", {ip(9), ip(200)});
    uint32_t s = 0;
    ASSERT_TRUE(emu_->fanSpeed(9, s));
    EXPECT_EQ(s, 200u);
}

