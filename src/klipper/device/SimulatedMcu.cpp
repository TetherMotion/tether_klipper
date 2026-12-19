// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file SimulatedMcu.cpp
 * @brief See SimulatedMcu.hpp.
 */

#include "tether/klipper/device/SimulatedMcu.hpp"

#include "tether/klipper/config/StandardCommands.hpp"

namespace tether::klipper::device {

SimulatedMcu SimulatedMcu::standard(uint32_t clockFreqHz)
{
    config::KlipperConfig cfg;
    config::withStandardCommands(cfg, clockFreqHz);
    // A real klippy config handshake also expects these shutdown/
    // startup responses (klippy sends shutdown/is_shutdown probes).
    cfg.addResponse("shutdown static_string_id=%s clock=%u")
        .addResponse("is_shutdown static_string_id=%s clock=%u")
        .addResponse("starting");
    return SimulatedMcu(cfg.build(), clockFreqHz);
}

SimulatedMcu::SimulatedMcu(protocol::DataDictionary dict,
                           uint32_t clockFreqHz)
    : dict_(std::move(dict)), freq_(clockFreqHz)
{
    h2d_ = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    d2h_ = std::make_shared<transport::LoopbackTransport::SharedBuffer>();
    hostT_ = std::make_shared<transport::LoopbackTransport>();
    devT_ = std::make_shared<transport::LoopbackTransport>();
    hostT_->wire(h2d_, d2h_);
    devT_->wire(d2h_, h2d_);
    hostT_->open();
    devT_->open();

    KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = freq_;
    dev_ = std::make_unique<KlipperDevice>(devT_, dict_, dcfg);
    dev_->start();
    // PeripheralEmu first: TrsyncEmu's endstop_query_state/endstop_home
    // handlers must overwrite its simple pin-level fallback.
    periph_ = std::make_unique<PeripheralEmu>(*dev_);
    emu_ = std::make_unique<TrsyncEmu>(*dev_);
    lastPump_ = std::chrono::steady_clock::now();
}

SimulatedMcu::~SimulatedMcu() = default;

void SimulatedMcu::pump()
{
    const auto now = std::chrono::steady_clock::now();
    const double dt =
        std::chrono::duration<double>(now - lastPump_).count();
    lastPump_ = now;
    advanceClockSeconds(dt);
    pumpDevice();
}

void SimulatedMcu::pumpDevice()
{
    dev_->pump();
    periph_->tick(*dev_);
    emu_->tick(*dev_);
}

void SimulatedMcu::advanceClockSeconds(double seconds)
{
    // advanceClock takes uint32 ticks (~24 s at 180 MHz); chunk longer
    // stalls (debugger pause, heavily loaded CI) instead of wrapping.
    uint64_t ticks = static_cast<uint64_t>(
        seconds * static_cast<double>(freq_));
    while (ticks > 0) {
        const uint32_t chunk = static_cast<uint32_t>(
            ticks > 0xF0000000ull ? 0xF0000000ull : ticks);
        dev_->advanceClock(chunk);
        ticks -= chunk;
    }
}

} // namespace tether::klipper::device
