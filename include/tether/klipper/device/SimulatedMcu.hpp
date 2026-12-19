#pragma once

/**
 * @file SimulatedMcu.hpp
 * @brief Simulated klippy MCU for master examples and tests.
 *
 * @details
 * Bundles the pieces a master host (HostInstance / McuSerial) needs to
 * talk to a virtual printer over a loopback transport:
 *
 *   - a LoopbackTransport pair (host end handed to the host's
 *     mcuTransportFactory, device end owned here),
 *   - a device::KlipperDevice serving the data dictionary and default
 *     commands,
 *   - a device::TrsyncEmu providing endstop/trsync/stepper behavior so
 *     homing, probing and motion actually execute,
 *   - a real-time virtual clock (pump() advances it by wall elapsed
 *     time, matching a real MCU).
 *
 * Usage with HostInstance:
 * @code
 *   device::SimulatedMcu sim;
 *   HostInstance::Options opts;
 *   opts.startArgs.configFile = "printer.cfg";
 *   auto hostT = sim.hostTransport();
 *   opts.mcuTransportFactory =
 *       [hostT](const std::string&, const std::string&)
 *           -> std::shared_ptr<transport::IByteStreamTransport> {
 *           return hostT;
 *       };
 *   HostInstance inst(std::move(opts));
 *   inst.reactor().registerTimer(
 *       [&sim](double et) { sim.pump(); return et + 0.001; },
 *       inst.reactor().monotonic());
 *   inst.run();
 * @endcode
 */

#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/device/PeripheralEmu.hpp"
#include "tether/klipper/device/TrsyncEmu.hpp"
#include "tether/klipper/protocol/DataDictionary.hpp"
#include "tether/klipper/transport/IByteStreamTransport.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

#include <chrono>
#include <cstdint>
#include <memory>

namespace tether::klipper::device {

class SimulatedMcu {
public:
    /**
     * @brief Simulated MCU with the standard command dictionary
     * (connect/config/trsync/stepper motion) at @p clockFreqHz.
     */
    static SimulatedMcu standard(uint32_t clockFreqHz = 180000000);

    /**
     * @brief Simulated MCU serving @p dict.  The dictionary must include
     * the standard commands for a master connect to succeed (use
     * config::withStandardCommands when building it).
     */
    explicit SimulatedMcu(protocol::DataDictionary dict,
                          uint32_t clockFreqHz = 180000000);
    ~SimulatedMcu();

    SimulatedMcu(const SimulatedMcu&) = delete;
    SimulatedMcu& operator=(const SimulatedMcu&) = delete;
    // Movable: the device/emu objects are heap-allocated so their
    // addresses (captured by registered command handlers) stay valid.
    SimulatedMcu(SimulatedMcu&&) noexcept = default;
    SimulatedMcu& operator=(SimulatedMcu&&) noexcept = default;

    /// Host-side transport for HostInstance::Options::mcuTransportFactory
    /// (or KlippyHost/McuSerial consumers).
    std::shared_ptr<transport::IByteStreamTransport> hostTransport() const
    {
        return hostT_;
    }

    /// Device-side object (advanced clock, inspected state).
    KlipperDevice& device() { return *dev_; }
    const KlipperDevice& device() const { return *dev_; }

    /// Firmware behavior model (endstops, trsyncs, steppers, probe
    /// hooks).  Tests can tweak emu() knobs (e.g. defaultTriggerSteps,
    /// onStepMoveStart) before pumping.
    TrsyncEmu& emu() { return *emu_; }
    const TrsyncEmu& emu() const { return *emu_; }

    /// GPIO peripheral emulation (config_*/query for endstop, ADC, PWM,
    /// digital-out, fan).  Constructed BEFORE emu_ so TrsyncEmu's
    /// motion-aware endstop_query_state/endstop_home handlers overwrite
    /// PeripheralEmu's simple pin-level fallback (CommandTable is
    /// last-write-wins).  Tests can inject pin levels / ADC values via
    /// periph().setEndstopLevel / setAnalogValue.
    PeripheralEmu& periph() { return *periph_; }
    const PeripheralEmu& periph() const { return *periph_; }

    const protocol::DataDictionary& dictionary() const { return dict_; }
    uint32_t clockFreqHz() const { return freq_; }

    /**
     * @brief Advance the virtual clock by wall time elapsed since the
     * previous pump(), then pump the device and emu.  Register on the
     * host reactor at ~1 kHz (see file doc) or call from a loop.
     */
    void pump();

    /**
     * @brief Pump the device and emu WITHOUT advancing the virtual
     * clock.  Pair with advanceClockSeconds() so the caller can slave
     * the device clock to an external timebase — e.g. the reactor
     * monotonic delta in synchronous pumps (the master fixture's
     * syncDeviceClock pattern).  With wall-clock advance, a pump loop
     * faster than real time lets monotonic outrun the device clock,
     * inflating estPrintTime enough to skip stepgen windows.
     */
    void pumpDevice();

    /**
     * @brief Advance the virtual clock by @p seconds (chunked; does
     * not pump the device).
     */
    void advanceClockSeconds(double seconds);

private:
    protocol::DataDictionary dict_;
    uint32_t freq_;
    std::shared_ptr<transport::LoopbackTransport::SharedBuffer> h2d_, d2h_;
    std::shared_ptr<transport::LoopbackTransport> hostT_, devT_;
    std::unique_ptr<KlipperDevice> dev_;
    // Declaration order matters: periph_ registers its handlers before
    // emu_ so TrsyncEmu's endstop/trsync handlers take precedence, and
    // both are ticked after dev_->pump() in pumpDevice().
    std::unique_ptr<PeripheralEmu> periph_;
    std::unique_ptr<TrsyncEmu> emu_;
    std::chrono::steady_clock::time_point lastPump_;
};

} // namespace tether::klipper::device
