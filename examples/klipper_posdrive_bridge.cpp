/**
 * @file klipper_posdrive_bridge.cpp
 * @brief Klipper <-> EtherCAT bridge using the posdrive protocol (direct
 *        position + velocity feedforward) on AS715N drives in CSP mode.
 *
 * @details
 * This bridge is built purely on Tether + tether_klipper (no Klipper
 * firmware source).  It presents a virtual Klipper MCU to the host on a
 * PTY: the host (MetexonKlipper `direct-position-drive` branch or later)
 * connects with `drive_mode: position` axes and streams adaptive
 * position/velocity setpoints (`queue_posdrive`).  The bridge decodes
 * them in tether_klipper's Posdrive objects and, once per EtherCAT cycle,
 * writes the linearly interpolated position into the drive's CSP
 * target_position (0x607A) and the velocity feedforward into
 * target_velocity (0x60FF, counts/s - with host positions configured in
 * encoder counts this is a direct unit match).
 *
 * Axis assignment: drives are selected with --slave in bus order; the
 * n-th `config_posdrive` OID seen on the wire is bound to the n-th drive
 * (or use --map oid:slave,... for explicit binding).
 *
 * Usage:
 *   ./klipper_posdrive_bridge -i eth0 --slave 0 --slave2 1 --pty
 *     -> prints the PTY slave path; point the klipper printer.cfg
 *        [mcu ethercat] serial: at that path.
 *
 *   ./klipper_posdrive_bridge -i eth0 --serial /dev/pts/4
 *     -> use an externally created PTY pair (e.g. socat).
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <print>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include "tether/ethercat/HostSetup.hpp"
#include "common/ExampleHelpers.hpp"
#include "tether/drives/AS715N.hpp"
#include "tether/drives/AS715N/AS715NDriveInitializer.hpp"
#include "tether/drives/AS715N/AS715NPDO.hpp"
#include "tether/ethercat/Master.hpp"
#include "tether/ethercat/SlaveGroup.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/device/KlipperDevice.hpp"
#include "tether/klipper/transport/IByteStreamTransport.hpp"
#include "tether/klipper/transport/PosixSerialByteStream.hpp"
#include "tether/platform/Platform.hpp"
#include "tether/profiles/cia301/CiA402Defs.hpp"
#include "tether/profiles/cia402/CiA402Drive.hpp"
#include "tether/profiles/cia402/DS402Master.hpp"
#include "tether/utils/SignalHandler.hpp"

#include <argparse/argparse.hpp>

namespace {

constexpr const char* TAG = "posdrive_bridge";

using RxPDO = EtherCAT::Drives::AS715N_pdo::AS715N_RxPDO_1704;
using TxPDO = EtherCAT::Drives::AS715N_pdo::AS715N_TxPDO_1B04;
namespace kl = tether::klipper;

// ----------------------------------------------------------------------------
// Minimal fd-based byte-stream transport (PTY master side).
// ----------------------------------------------------------------------------
class FdByteStreamTransport final : public kl::transport::IByteStreamTransport {
public:
    explicit FdByteStreamTransport(int fd) : fd_(fd) {}

    bool open() override {
        if (fd_ < 0) return false;
        int flags = fcntl(fd_, F_GETFL, 0);
        fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
        return true;
    }
    bool isOpen() const override { return fd_ >= 0; }
    void close() override {
        if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
    }
    size_t write(std::span<const uint8_t> data) override {
        if (fd_ < 0) return 0;
        ssize_t n = ::write(fd_, data.data(), data.size());
        return n > 0 ? static_cast<size_t>(n) : 0;
    }
    size_t available() const override {
        if (fd_ < 0) return 0;
        int n = 0;
        if (ioctl(fd_, FIONREAD, &n) != 0) return 0;
        return static_cast<size_t>(n);
    }
    size_t read(uint8_t* out, size_t maxLen, bool) override {
        if (fd_ < 0) return 0;
        ssize_t n = ::read(fd_, out, maxLen);
        return n > 0 ? static_cast<size_t>(n) : 0;
    }

private:
    int fd_ = -1;
};

// ----------------------------------------------------------------------------
// Posdrive CSP motion controller: per-cycle interpolation of the assigned
// Posdrive object into the drive's target_position / target_velocity.
// ----------------------------------------------------------------------------
class PosdriveCspController final
    : public EtherCAT::DS402Master::IDriveMotionController {
public:
    PosdriveCspController(std::atomic<uint32_t>& mcuClockMirror,
                          uint32_t clockFreqHz)
        : mcuClockMirror_(mcuClockMirror), clockFreqHz_(clockFreqHz) {}

    /**@brief Bind a posdrive object (called from the bridge main thread). */
    void bindPosdrive(std::shared_ptr<kl::objects::Posdrive> pd) {
        std::lock_guard<std::mutex> lk(bindMutex_);
        posdrive_ = std::move(pd);
    }

    bool start(EtherCAT::CiA402Drive&) override { return true; }
    void stop(EtherCAT::CiA402Drive&) override {}

    bool update(EtherCAT::CiA402Drive& drive, double) override {
        auto* rx = static_cast<RxPDO*>(drive.getRxPDOBuffer());
        if (!rx) return false;

        rx->controlword =
            static_cast<uint16_t>(CiA402::ControlWord::EnableOperation);
        rx->modes_of_operation =
            static_cast<int8_t>(CiA402::OperatingMode::CyclicSyncPosition);

        std::shared_ptr<kl::objects::Posdrive> pd;
        {
            std::lock_guard<std::mutex> lk(bindMutex_);
            pd = posdrive_;
        }
        if (!pd) {
            // No axis bound yet: hold the current position.
            const auto* tx = static_cast<const TxPDO*>(drive.getTxPDOBuffer());
            if (tx) rx->target_position = tx->position_actual;
            rx->target_velocity = 0;
            return true;
        }

        uint32_t now32 = mcuClockMirror_.load(std::memory_order_relaxed);
        int64_t pos = pd->interpolatedPosition(now32);
        // Host positions are encoder counts (by klipper axis config); the
        // low 32 bits are wire-compatible with the drive's int32 target.
        rx->target_position = static_cast<int32_t>(pos);
        // Velocity feedforward: Q16.16 counts/s -> counts/s.
        rx->target_velocity = static_cast<int32_t>(pd->currentVelQ16() / 65536);
        return true;
    }

private:
    std::atomic<uint32_t>& mcuClockMirror_;
    uint32_t clockFreqHz_;
    std::mutex bindMutex_;
    std::shared_ptr<kl::objects::Posdrive> posdrive_;
};

} // namespace

int main(int argc, char* argv[])
{
    argparse::ArgumentParser program("klipper_posdrive_bridge", "1.0");
    Tether::Examples::addInterfaceArg(program);
    Tether::Examples::addSlaveArg(program);
    program.add_argument("--slave2")
        .help("Bus index of drive 2 (optional, multi-axis)")
        .default_value(-1)
        .scan<'i', int>();
    program.add_argument("--slave3")
        .help("Bus index of drive 3 (optional, multi-axis)")
        .default_value(-1)
        .scan<'i', int>();
    program.add_argument("--pty")
        .help("Create a PTY pair and print the slave path for klippy")
        .default_value(false)
        .implicit_value(true);
    program.add_argument("--serial")
        .help("Serial device / existing pts path klippy connects to "
              "(alternative to --pty)")
        .default_value(std::string(""));
    program.add_argument("--clock-freq")
        .help("Virtual MCU clock frequency in Hz (default 50000000)")
        .default_value(50000000u)
        .scan<'u', uint32_t>();
    program.add_argument("--debug")
        .default_value(std::string(""))
        .help("Comma-separated Tether debug flags.");

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    const std::string iface = EtherCAT::HAL::resolveInterface(
        program.get<std::string>("--interface"), TAG);
    const auto slave_indices_opt =
        Tether::Examples::resolveSlaveIndices(program, {"--slave", "--slave2", "--slave3"});
    if (!slave_indices_opt) return 1;
    const std::vector<uint16_t> slave_indices = *slave_indices_opt;
    const uint32_t clockFreq = program.get<uint32_t>("--clock-freq");
    const bool usePty = program.get<bool>("--pty");
    const std::string serialPath = program.get<std::string>("--serial");

    if (!usePty && serialPath.empty()) {
        std::print(stderr, "Need --pty or --serial <path>\n");
        return 1;
    }

    Tether::Platform::ensureRealtimeKernelOrExit();

    TETHER_LOGI(TAG, "klipper_posdrive_bridge - iface={} slaves={} clock={}Hz",
                iface, slave_indices.size(), clockFreq);

    // ------------------------------------------------------------------
    // Klipper device (virtual MCU) on PTY or serial
    // ------------------------------------------------------------------
    int ptyMasterFd = -1;
    std::shared_ptr<kl::transport::IByteStreamTransport> transport;
    if (usePty) {
        int slaveFd = -1;
        char slaveName[128] = {0};
        if (openpty(&ptyMasterFd, &slaveFd, slaveName, nullptr, nullptr) != 0) {
            TETHER_LOGE(TAG, "openpty failed: {}", strerror(errno));
            return 1;
        }
        ::close(slaveFd); // klippy opens the slave path itself
        // Raw mode on the master side (no echo/line processing).
        struct termios tio{};
        tcgetattr(ptyMasterFd, &tio);
        cfmakeraw(&tio);
        tcsetattr(ptyMasterFd, TCSANOW, &tio);
        transport = std::make_shared<FdByteStreamTransport>(ptyMasterFd);
        std::print("klipper MCU serial path: {}\n", slaveName);
        std::print("  -> use in printer.cfg: [mcu ethercat] serial: {}\n",
                   slaveName);
        fflush(stdout);
    } else {
        transport = std::make_shared<kl::transport::PosixSerialByteStream>(
            serialPath, 250000);
    }

    kl::config::KlipperConfig klcfg;
    kl::config::withStandardCommands(klcfg, clockFreq);
    kl::config::withPosdriveCommands(klcfg);
    auto dict = klcfg.build();

    kl::device::KlipperDeviceConfig dcfg;
    dcfg.clockFreqHz = clockFreq;
    kl::device::KlipperDevice device(transport, dict, dcfg);
    device.enablePosdriveMotion();
    if (!device.start()) {
        TETHER_LOGE(TAG, "Failed to open klipper transport");
        return 1;
    }
    TETHER_LOGI(TAG, "Virtual MCU ready (posdrive commands registered)");

    // ------------------------------------------------------------------
    // EtherCAT master + AS715N drives in CSP mode
    // ------------------------------------------------------------------
    EtherCAT::DS402Master master;
    EtherCAT::HostEtherNetSession session;
    Tether::Utils::SignalHandler sig;
    if (!EtherCAT::bringUpHost(session, master.ethercatMaster(),
                                     iface, EtherCAT::EncapsulationConfig{}, TAG, &sig)) {
        return 5;
    }
    EtherCAT::HostSessionGuard host_guard(session, [&master] {
        master.stopDistributedClocks();
        master.stop();
    });

    using Init = EtherCAT::Drives::AS715N::AS715NDriveInitializer;
    std::vector<std::unique_ptr<Init>> inits;
    std::vector<PosdriveCspController*> controllers;
    std::atomic<uint32_t> mcuClockMirror{0};

    if (!master.startDistributedClocks(EtherCAT::DC::DCConfig::defaults())) {
        TETHER_LOGE(TAG, "Failed to start distributed clocks");
        return 5;
    }

    const auto pdo_assignment =
        EtherCAT::Drives::AS715N_pdo::makePDOAssignment(
            EtherCAT::Drives::AS715N_pdo::RxPDO_1704,
            EtherCAT::Drives::AS715N_pdo::TxPDO_1B04);

    for (uint16_t idx : slave_indices) {
        auto init = std::make_unique<Init>(master, idx, TAG);
        if (!init->init(pdo_assignment)) {
            TETHER_LOGE(TAG, "AS715N init failed for slave {}", idx);
            return 6;
        }
        inits.push_back(std::move(init));
    }

    // Start the cyclic exchange before enabling (required for OP transition).
    EtherCAT::Master::RealtimeMotionLoopConfig loop_config;
    loop_config.cycle_period_us = 1000;
    if (!master.startRealtimeMotionControlLoop(loop_config)) {
        TETHER_LOGE(TAG, "Failed to start realtime motion loop");
        return 7;
    }

    // CSP operating mode + enable each drive; register a posdrive CSP
    // controller per axis.
    for (size_t i = 0; i < slave_indices.size(); ++i) {
        uint16_t idx = slave_indices[i];
        auto* drive = master.driveBySlaveIndex(idx);
        if (!drive) {
            TETHER_LOGE(TAG, "No drive object for slave {}", idx);
            return 6;
        }
        // Torque limits / max profile velocity live in the cyclic frame and
        // must be initialised once (the controller only writes CW/mode/
        // position/velocity).
        if (auto* rx = drive->rxPDO<RxPDO>()) {
            rx->positive_torque_limit = 1000;
            rx->negative_torque_limit = 1000;
            rx->max_profile_velocity = 100000;
        }
        auto controller = std::make_unique<PosdriveCspController>(
            mcuClockMirror, clockFreq);
        controllers.push_back(controller.get());
        if (!master.addMotionController(idx, std::move(controller))) {
            TETHER_LOGE(TAG, "addMotionController failed for slave {}", idx);
            return 7;
        }
        bool enabled = false;
        for (int attempt = 0; attempt < 3 && !enabled; ++attempt) {
            drive->resetFault();
            enabled = master.enableDrive(idx, 5000);
        }
        if (!enabled) {
            TETHER_LOGE(TAG, "Slave {}: drive enable failed", idx);
            return 8;
        }
        TETHER_LOGI(TAG, "Slave {}: enabled in CSP", idx);
    }

    // ------------------------------------------------------------------
    // Main loop: pump the klipper device, advance the virtual MCU clock in
    // real time, tick posdrives, bind oids to drives in order of appearance.
    // ------------------------------------------------------------------
    TETHER_LOGI(TAG, "Bridge running - waiting for klippy to connect");
    auto t0 = std::chrono::steady_clock::now();
    auto lastClockAdvance = t0;
    uint64_t clockBase = device.clock().ticks32();
    std::vector<bool> assigned(slave_indices.size(), false);
    std::vector<uint8_t> boundOids;

    while (!sig.stop_requested()) {
        device.pump();

        // Advance the virtual MCU clock by the real elapsed time.
        auto now = std::chrono::steady_clock::now();
        uint64_t elapsedNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                now - lastClockAdvance).count());
        if (elapsedNs >= 1000000) { // advance in ~1ms quanta
            uint32_t ticks = static_cast<uint32_t>(
                (static_cast<uint64_t>(clockFreq) * elapsedNs) / 1000000000ull);
            device.advanceClock(device.clock().ticks32() + ticks);
            clockBase += ticks;
            lastClockAdvance = now;
        }
        mcuClockMirror.store(static_cast<uint32_t>(clockBase),
                             std::memory_order_relaxed);

        device.tickPosdrives();

        // Bind newly configured posdrive oids to free drives in order.
        for (const auto& [oid, pd] : device.posdrives()) {
            if (std::find(boundOids.begin(), boundOids.end(), oid) !=
                boundOids.end()) {
                continue;
            }
            bool bound = false;
            for (size_t i = 0; i < controllers.size(); ++i) {
                if (!assigned[i]) {
                    controllers[i]->bindPosdrive(pd);
                    assigned[i] = true;
                    boundOids.push_back(oid);
                    TETHER_LOGI(TAG, "Bound posdrive oid {} to slave {}",
                                oid, slave_indices[i]);
                    bound = true;
                    break;
                }
            }
            if (!bound) {
                TETHER_LOGE(TAG, "No free drive for posdrive oid {}", oid);
            }
        }

        if (device.isShutdown()) {
            TETHER_LOGE(TAG, "Klipper device in shutdown state");
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    TETHER_LOGI(TAG, "Shutting down");
    return 0;
}
