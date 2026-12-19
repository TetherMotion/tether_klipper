/**
 * @file SerialLineControl.hpp
 * @brief POSIX serial line-control sequences for MCU reset/recovery.
 *
 * @details
 * Ports the upstream klippy serialhdl.py reset sequences (pinned Klipper
 * ce7002bed):
 *
 *   - stk500v2Leave()  — serialhdl.stk500v2_leave: runs on every UART
 *     connect to kick an AVR stk500v2 bootloader back to normal mode.
 *   - arduinoReset()   — serialhdl.arduino_reset: DTR toggle reset.
 *   - cheetahReset()   — serialhdl.cheetah_reset: Fysetc Cheetah RTS/DTR
 *     dance that disables the stateful bootloader circuitry.
 *
 * Each function opens its own transient handle on the port (like upstream
 * opens a fresh pyserial.Serial), performs the sequence with the same
 * baud/timing steps, and closes. Pauses use sleep_for() rather than
 * reactor.pause(): upstream yields the reactor cooperatively, but master
 * invokes these synchronously from the firmware-restart/connect path and
 * the wall-clock timing is what the hardware cares about.
 */

#pragma once

#include <cstdint>
#include <string>

namespace tether::klipper::host {

class SerialLineControl {
public:
    /**
     * @brief Upstream stk500v2_leave: 2400 -> 115200 baud, escape write.
     *
     * Clears HUPCL, requests a dummy 2400 baud read, switches to 115200,
     * writes the stk500v2 leave-programmer sequence
     * (\\x1b\\x01\\x00\\x01\\x0e\\x11\\x04), drains the reply, and restores
     * @p origBaud (pass 0 to skip the restore — the handle is transient).
     *
     * @return false if the port could not be opened/configured.
     */
    static bool stk500v2Leave(const std::string& port, uint32_t origBaud);

    /**
     * @brief Upstream arduino_reset: open @2400, DTR toggle.
     * @return false if the port could not be opened/configured.
     */
    static bool arduinoReset(const std::string& port);

    /**
     * @brief Upstream cheetah_reset: RTS-asserted open @2400, DTR/RTS dance.
     * @return false if the port could not be opened/configured.
     */
    static bool cheetahReset(const std::string& port);
};

} // namespace tether::klipper::host
