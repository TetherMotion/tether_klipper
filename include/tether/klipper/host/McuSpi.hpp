#ifndef TETHER_KLIPPER_HOST_MCU_SPI_HPP
#define TETHER_KLIPPER_HOST_MCU_SPI_HPP

// MCU_SPI — port of upstream klippy/extras/bus.py MCU_SPI +
// MCU_SPI_from_config + resolve_bus_name (pinned Klipper commit
// ce7002b).  SPI peripheral object bound to an MCU: emits
// config_spi*/spi_set_bus config commands and provides spi_send /
// spi_transfer helpers.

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
/// Upstream resolve_bus_name(mcu, param, bus): resolve an enum-valued
/// bus parameter ('spi_bus'/'i2c_bus' or fallback 'bus') to the enum
/// key name used in MCU config commands.  Returns the resolved bus
/// token ("" models upstream bus=0 / no enumeration).
///
std::string resolveBusName(Mcu& mcu, const std::string& param,
                           const std::optional<std::string>& bus);

///
/// Upstream MCU_SPI.  Construct via mcuSpiFromConfig (the
/// MCU_SPI_from_config helper) or directly.
///
class McuSpi {
public:
    /**
     * @param mcu MCU the bus is attached to.
     * @param bus spi_bus config value (enum key or raw); nullopt = unset.
     * @param pin CS pin name on the MCU; nullopt = config_spi_without_cs
     *        ('None' pin in config).
     * @param mode SPI mode (0-3).
     * @param speed SPI clock rate in Hz.
     * @param swPins Optional {miso, mosi, sclk} software-bus pin names.
     * @param csActiveHigh CS polarity.
     */
    McuSpi(Mcu& mcu, std::optional<std::string> bus,
           std::optional<std::string> pin, int mode, int speed,
           std::optional<std::array<std::string, 3>> swPins = std::nullopt,
           bool csActiveHigh = false);

    int getOid() const { return oid_; }
    Mcu& getMcu() const { return mcu_; }
    uint32_t getCommandQueue() const { return cmdQueue_; }

    /// Upstream setup_shutdown_msg(shutdown_seq).
    void setupShutdownMsg(const std::vector<uint8_t>& shutdownSeq);

    /// Upstream build_config (registered as config callback).
    void buildConfig();

    /// Upstream spi_send(data, minclock=0, reqclock=0).
    void spiSend(const std::vector<uint8_t>& data, int64_t minClock = 0,
                 int64_t reqClock = 0);
    /// Upstream spi_transfer(data, minclock=0, reqclock=0) — coroutine.
    Task<ResponseParams> spiTransfer(
        const std::vector<uint8_t>& data, int64_t minClock = 0,
        int64_t reqClock = 0);
    /// Upstream spi_transfer_with_preface.
    Task<ResponseParams> spiTransferWithPreface(
        const std::vector<uint8_t>& prefaceData,
        const std::vector<uint8_t>& data, int64_t minClock = 0,
        int64_t reqClock = 0);

private:
    Mcu& mcu_;
    std::optional<std::string> bus_;
    std::optional<std::string> pin_;
    int mode_ = 0;
    int speed_ = 0;
    std::optional<std::array<std::string, 3>> swPins_;
    bool csActiveHigh_ = false;
    int oid_ = 0;
    std::string configFmt_;
    std::string configFmtTicks_;
    bool configFmtResolved_ = false;
    uint32_t cmdQueue_ = 0;
    std::optional<McuCommand> spiSendCmd_;
    std::optional<McuQueryCommand> spiTransferCmd_;
};

///
/// Upstream MCU_SPI_from_config(config, mode, pin_option="cs_pin",
/// default_speed=100000, share_type=None, cs_active_high=False).
///
std::shared_ptr<McuSpi> mcuSpiFromConfig(
    ConfigWrapper& config, int mode, const std::string& pinOption = "cs_pin",
    int defaultSpeed = 100000,
    const std::optional<std::string>& shareType = std::nullopt,
    bool csActiveHigh = false);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_MCU_SPI_HPP
