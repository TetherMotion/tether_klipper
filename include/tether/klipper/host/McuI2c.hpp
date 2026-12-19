#ifndef TETHER_KLIPPER_HOST_MCU_I2C_HPP
#define TETHER_KLIPPER_HOST_MCU_I2C_HPP

// McuI2c — port of upstream klippy/extras/bus.py MCU_I2C +
// MCU_I2C_from_config (pinned Klipper commit
// ce7002bedf37e938bb483572949f3703ac6476cb).
//
// I2C peripheral object bound to an MCU: emits config_i2c +
// i2c_set_bus/i2c_set_software_bus/i2c_set_sw_bus config commands and
// provides i2c_write / i2c_read / i2c_transfer helpers.  Reads are
// coroutines (Task<ResponseParams>) matching McuQueryCommand::send;
// writes are fire-and-forget command-queue sends (upstream send_wait_ack
// is also fire-and-forget in this port).

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;

///
/// Upstream MCU_I2C.
///
class McuI2c {
public:
    /**
     * @param mcu MCU the bus is attached to.
     * @param bus i2c_bus config value (enum key or raw); nullopt = unset.
     * @param addr I2C device address (7-bit).
     * @param speed I2C clock rate in Hz.
     * @param swPins Optional {scl, sda} software-bus pin names.
     * @param asyncWriteOnly Upstream async_write_only: writes use the
     *        i2c_transfer command with read_len=0 and report bus status
     *        asynchronously (error is logged, not fatal).
     */
    McuI2c(Mcu& mcu, std::optional<std::string> bus, int addr, int speed,
           std::optional<std::array<std::string, 2>> swPins = std::nullopt,
           bool asyncWriteOnly = false);

    int getOid() const { return oid_; }
    Mcu& getMcu() const { return mcu_; }
    int getI2cAddress() const { return i2cAddress_; }
    uint32_t getCommandQueue() const { return cmdQueue_; }

    /// Upstream build_config (registered as config callback).
    void buildConfig();
    /// Upstream _handle_connect — flush pre-config writes.
    void handleConnect();

    /// Upstream i2c_write_noack(data, minclock, reqclock).
    void i2cWriteNoack(const std::vector<uint8_t>& data,
                       int64_t minClock = 0, int64_t reqClock = 0);
    /// Upstream i2c_write(data, minclock, reqclock, retry) — fire-and-forget
    /// for the new-style i2c_write command; queues pre-config writes.
    /// For the legacy i2c_transfer path use i2cWriteAsync so the bus
    /// status check (and shutdown on error) is awaited.
    void i2cWrite(const std::vector<uint8_t>& data, int64_t minClock = 0,
                  int64_t reqClock = 0, bool retry = true);
    /// Coroutine form of i2c_write: awaits the transfer response and
    /// performs the upstream i2c_bus_status check (invoke_shutdown on
    /// error).  Returns the transfer response params.
    Task<ResponseParams> i2cWriteAsync(std::vector<uint8_t> data,
                                       int64_t minClock = 0,
                                       int64_t reqClock = 0,
                                       bool retry = true);
    /// Upstream i2c_read(write, read_len, retry) — coroutine.
    Task<ResponseParams> i2cRead(std::vector<uint8_t> write,
                                 uint32_t readLen, bool retry = true);
    ///
    /// Upstream i2c_transfer(write, read_len, minclock, reqclock, retry).
    /// Non-SUCCESS bus status invokes printer shutdown (upstream
    /// invoke_shutdown).  In fileoutput mode returns an empty response.
    ///
    Task<ResponseParams> i2cTransfer(std::vector<uint8_t> write,
                                     uint32_t readLen = 0,
                                     int64_t minClock = 0,
                                     int64_t reqClock = 0, bool retry = true);

private:
    /// Upstream _async_write_status.
    void asyncWriteStatus(const ResponseParams& params);

    Mcu& mcu_;
    std::optional<std::string> bus_;
    int i2cAddress_ = 0;
    int speed_ = 0;
    bool asyncWriteOnly_ = false;
    int oid_ = 0;
    uint32_t cmdQueue_ = 0;
    std::string configFmt_;
    std::string configFmtTicks_;
    bool configFmtResolved_ = false;
    /// Upstream _to_write — writes issued before build_config ran.
    std::vector<std::vector<uint8_t>> pendingWrites_;
    bool configured_ = false;

    std::optional<McuCommand> i2cWriteCmd_;
    std::optional<McuCommand> i2cWriteOnlyCmd_;
    std::optional<McuQueryCommand> i2cReadCmd_;
    std::optional<McuQueryCommand> i2cTransferCmd_;
    /// Old-style i2c_transfer-as-command fallback for fileoutput.
    bool fileoutputWriteOnly_ = false;
    std::shared_ptr<AsyncResponseHandle> asyncStatusHandle_;
    /// Tail of the in-flight transfer chain: upstream i2c transfers
    /// block on the response so at most one i2c_response waiter exists
    /// per (name, oid); master detaches writes, so transfers are chained
    /// FIFO to preserve that invariant.
    std::shared_ptr<Completion<void>> transferTail_;
};

///
/// Upstream MCU_I2C_from_config(config, default_addr, default_speed,
/// async_write_only).
///
std::shared_ptr<McuI2c> mcuI2cFromConfig(
    ConfigWrapper& config, std::optional<int> defaultAddr = std::nullopt,
    int defaultSpeed = 100000, bool asyncWriteOnly = false);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MCU_I2C_HPP
