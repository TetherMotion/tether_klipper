/**
 * @file klipper_posdrive_sim.cpp
 * @brief Posdrive test harness: virtual Klipper MCU with posdrive protocol
 *        over TCP, with simulated drive position readback.
 *
 * @details
 * Serves a tether_klipper device on a TCP port (server mode) so a real
 * klippy host can connect via `serial: tcp:127.0.0.1:<port>` (MetexonKlipper
 * with socket support).  Posdrive setpoints are consumed in real time; the
 * interpolated position is fed back as the drive's actual position (ideal
 * drive simulation).  Segment/underrun events are logged to stdout.
 *
 * Usage:
 *   ./klipper_posdrive_sim --port 3777 [--clock-freq 50000000] [--verbose]
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>

#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/device/PeripheralEmu.hpp"
#include "tether/klipper/device/TrsyncEmu.hpp"
#include "tether/klipper/transport/TcpStreamTransport.hpp"

#include <argparse/argparse.hpp>

namespace kl = tether::klipper;

int main(int argc, char* argv[]) {
    argparse::ArgumentParser program("klipper_posdrive_sim", "1.0");
    program.add_argument("--port")
        .help("TCP listen port")
        .default_value(3777)
        .scan<'i', int>();
    program.add_argument("--clock-freq")
        .help("Virtual MCU clock frequency in Hz")
        .default_value(50000000u)
        .scan<'u', uint32_t>();
    program.add_argument("--verbose")
        .default_value(false)
        .implicit_value(true);

    try {
        program.parse_args(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }

    const uint16_t port = static_cast<uint16_t>(program.get<int>("--port"));
    const uint32_t clockFreq = program.get<uint32_t>("--clock-freq");
    const bool verbose = program.get<bool>("--verbose");

    kl::transport::TcpTransportConfig tc;
    tc.mode = "server";
    tc.port = port;
    auto transport = std::make_shared<kl::transport::TcpStreamTransport>(tc);

    kl::config::KlipperConfig klcfg;
    kl::config::withStandardCommands(klcfg, clockFreq);
    kl::config::withPosdriveCommands(klcfg);
    auto dict = klcfg.build();

    kl::device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = clockFreq;
    kl::device::KlipperDevice device(transport, dict, dcfg);
    device.enablePosdriveMotion();
    // GPIO peripheral emulation (endstop/ADC/PWM/digital-out/fan) so the
    // hardware-campaign scenario groups 2/3/6 can exercise the full
    // peripheral command set over the wire.  Simulated pin levels/ADC
    // values are static unless changed through the emu API.
    kl::device::PeripheralEmu periph(device);
    // Motion-aware trsync/endstop/stepper emulation (same model the
    // master test fixture uses) so a klippy host can run real homing and
    // stepping flows, not just posdrive.  Registered after PeripheralEmu
    // so its endstop_query_state/queue_step handlers take precedence.
    kl::device::TrsyncEmu motionEmu(device);

    std::printf("klipper_posdrive_sim: listening on tcp port %u, clock %u Hz\n",
                port, clockFreq);
    std::printf("  klippy config: [mcu sim] serial: tcp:127.0.0.1:%u\n", port);
    std::fflush(stdout);

    if (!device.start()) {
        std::fprintf(stderr, "Failed to open transport\n");
        return 1;
    }

    auto lastAdvance = std::chrono::steady_clock::now();
    uint64_t clockBase = device.clock().ticks32();
    uint64_t lastReportMs = 0;

    for (;;) {
        device.pump();

        // Advance the virtual MCU clock in real time.
        auto now = std::chrono::steady_clock::now();
        uint64_t elapsedNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                now - lastAdvance).count());
        if (elapsedNs >= 500000) { // ~0.5 ms quanta
            uint32_t ticks = static_cast<uint32_t>(
                (static_cast<uint64_t>(clockFreq) * elapsedNs) / 1000000000ull);
            clockBase += ticks;
            device.advanceClock(ticks);
            lastAdvance = now;
        }

        device.tickPosdrives();
        periph.tick(device);
        motionEmu.tick(device);

        if (verbose) {
            uint64_t ms = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    now.time_since_epoch()).count());
            if (ms - lastReportMs >= 1000) {
                lastReportMs = ms;
                for (const auto& [oid, pd] : device.posdrives()) {
                    int64_t pos = pd->interpolatedPosition(
                        static_cast<uint32_t>(clockBase));
                    std::printf("  oid %u: pos=%lld vel=%.1f u/s coasting=%d "
                                "batches=%zu\n", oid,
                                static_cast<long long>(pos),
                                pd->currentVelQ16() / 65536.0,
                                static_cast<int>(pd->coasting()),
                                pd->pendingBatches());
                }
                std::fflush(stdout);
            }
        }

        static bool shutdownReported = false;
        if (device.isShutdown() && !shutdownReported) {
            shutdownReported = true;
            std::fprintf(stderr, "DEVICE SHUTDOWN (underrun)\n");
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return 0;
}
