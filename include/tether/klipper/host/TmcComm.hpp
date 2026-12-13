#pragma once

/**
 * @file TmcComm.hpp
 * @brief TMC stepper-driver transports, porting upstream
 * klippy/extras/tmc_uart.py and the SPI helpers of tmc2130.py/tmc2660.py
 * (pinned Klipper commit ce7002b).
 *
 * - TmcUartBitbang: shared per-(rx_pin,tx_pin,select_pins) UART bitbang
 *   engine stored on the pin_params['class'] slot (PrinterPins::pinClass).
 * - TmcAnalogMux: select_pins polarity mux for multi-drop UART.
 * - PrinterTmcUartShared: the 'tmc_uart' printer object holding the
 *   per-MCU mutexes (upstream PrinterTMCUartMutexes).
 * - McuTmcUart: per-driver UART transport (upstream MCU_TMC_uart).
 * - McuTmcSpiChain / McuTmcSpi: SPI daisy-chain transport
 *   (upstream MCU_TMC_SPI_chain / MCU_TMC_SPI).
 * - McuTmc2660Spi: TMC2660 RDSEL-based SPI transport
 *   (upstream MCU_TMC2660_SPI).
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/TmcField.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class Mcu;
class Printer;

/**
 * @brief Raw register read result (upstream get_register_raw dict).
 * `data` is disengaged when the UART decode failed (upstream data=None).
 */
struct TmcRegRaw {
    std::optional<uint32_t> data;
    double receiveTime = 0.;
    /// SPI status byte; 0 for UART (upstream has no 'spi_status' key).
    int spiStatus = 0;
};

/**
 * @brief Common interface implemented by the per-driver transports
 * (upstream MCU_TMC_uart / MCU_TMC_SPI / MCU_TMC2660_SPI duck type).
 */
class TmcDevice {
public:
    virtual ~TmcDevice() = default;

    /// Upstream get_fields().
    virtual TmcFieldHelper& fields() = 0;
    /// Upstream name_to_reg (register name -> device address).
    virtual const std::map<std::string, uint32_t>& nameToReg()
        const = 0;
    /// Upstream self.name — last word of the config section name.
    virtual const std::string& name() const = 0;
    /// Upstream get_register_raw(reg_name). regName is taken by value:
    /// coroutine parameters must not be references — a caller's
    /// temporary dies at the end of the full expression while the
    /// coroutine is still suspended.
    virtual Task<TmcRegRaw> getRegisterRaw(std::string regName) = 0;
    /// Upstream get_register(reg_name) — returns data (0 when absent).
    virtual Task<uint32_t> getRegister(std::string regName);
    /// Upstream set_register(reg_name, val, print_time=None).
    virtual Task<void> setRegister(
        std::string regName, uint32_t value,
        std::optional<double> printTime) = 0;
    /// Upstream get_tmc_frequency() — disengaged for TMC2660.
    virtual std::optional<double> tmcFrequency() const = 0;
    /// Upstream get_mcu().
    virtual Mcu* getMcu() = 0;
};

// ---------------------------------------------------------------------------
// TMC uart analog mux (upstream MCU_analog_mux)
// ---------------------------------------------------------------------------

class TmcAnalogMux {
public:
    TmcAnalogMux(Mcu& mcu, uint32_t cmdQueue,
                 const std::vector<std::string>& selectPinsDesc);

    /// Upstream build_config (registered as config callback).
    void buildConfig();
    /// Upstream get_instance_id(select_pins_desc).
    std::vector<int> getInstanceId(
        const std::vector<std::string>& selectPinsDesc);
    /// Upstream activate(instance_id).
    void activate(const std::vector<int>& instanceId);

private:
    Mcu& mcu_;
    uint32_t cmdQueue_;
    std::vector<int> oids_;
    std::vector<std::string> pins_;
    std::vector<int> pinValues_; // -1 per pin initially
    std::optional<McuCommand> updatePinCmd_;
};

// ---------------------------------------------------------------------------
// Shared per-MCU UART mutexes (upstream PrinterTMCUartMutexes +
// lookup_tmc_uart_mutex)
// ---------------------------------------------------------------------------

/// The 'tmc_uart' printer object holding per-MCU shared mutexes.
class PrinterTmcUartShared : public PrinterObject {
public:
    explicit PrinterTmcUartShared(Printer* printer)
        : PrinterObject(printer) {}
    /// Upstream pmutexes.mcu_to_mutex[mcu].
    std::map<Mcu*, ReactorMutex> mcuMutexes;
};

/// Upstream lookup_tmc_uart_mutex(mcu) — returns a shared ReactorMutex.
ReactorMutex lookupTmcUartMutex(Mcu& mcu);

// ---------------------------------------------------------------------------
// TMC uart bitbang engine (upstream MCU_TMC_uart_bitbang)
// ---------------------------------------------------------------------------

class TmcUartBitbang {
public:
    TmcUartBitbang(const PinParams& rxParams, const PinParams& txParams,
                   std::optional<std::vector<std::string>>
                       selectPinsDesc);

    /// Upstream build_config (registered as config callback).
    void buildConfig();
    /// Upstream register_instance — returns the instance id (nullopt
    /// without analog mux).
    std::optional<std::vector<int>> registerInstance(
        const PinParams& rxParams, const PinParams& txParams,
        const std::optional<std::vector<std::string>>& selectPinsDesc,
        int addr);

    /// Upstream reg_read(instance_id, addr, reg). instanceId is taken
    /// by value — coroutine parameters must not be references (a
    /// caller's temporary dies while the coroutine is suspended).
    Task<TmcRegRaw> regRead(std::optional<std::vector<int>> instanceId,
                            int addr, uint32_t reg);
    /// Upstream reg_write — fire-and-forget; the response task is kept
    /// alive in pendingWrites_.
    void regWrite(const std::optional<std::vector<int>>& instanceId, int addr,
                  uint32_t reg, uint32_t val,
                  std::optional<double> printTime);

    Mcu* getMcu() { return &mcu_; }
    /// Upstream self.mutex (shared per-MCU).
    ReactorMutex& mutex() { return mutex_; }
    /// Drops completed fire-and-forget write tasks (housekeeping).
    void reapWrites();

private:
    // Upstream _calc_crc8 / _add_serial_bits / _encode_* / _decode_read.
    static uint8_t calcCrc8(const std::vector<uint8_t>& data);
    static std::vector<uint8_t> addSerialBits(const std::vector<uint64_t>& data);
    static std::vector<uint8_t> encodeRead(uint8_t sync, int addr,
                                           uint32_t reg);
    static std::vector<uint8_t> encodeWrite(uint8_t sync, int addr,
                                            uint32_t reg, uint32_t val);
    static std::optional<uint32_t> decodeRead(uint32_t reg,
                                              const std::string& data);

    Mcu& mcu_;
    ReactorMutex mutex_;
    int pullup_ = 0;
    std::string rxPin_;
    std::string txPin_;
    int oid_ = 0;
    uint32_t cmdQueue_ = 0;
    std::unique_ptr<TmcAnalogMux> analogMux_;
    /// Upstream self.instances — set of (instance_id, addr).
    std::set<std::pair<std::optional<std::vector<int>>, int>> instances_;
    std::optional<McuQueryCommand> tmcuartSendCmd_;
    std::vector<Task<ResponseParams>> pendingWrites_;
};

/// Upstream lookup_tmc_uart_bitbang(config, max_addr).
struct TmcUartLookup {
    std::optional<std::vector<int>> instanceId;
    int addr = 0;
    std::shared_ptr<TmcUartBitbang> uart;
};
TmcUartLookup lookupTmcUartBitbang(ConfigWrapper& config, int maxAddr);

// ---------------------------------------------------------------------------
// Per-driver UART transport (upstream MCU_TMC_uart)
// ---------------------------------------------------------------------------

class McuTmcUart : public TmcDevice {
public:
    McuTmcUart(ConfigWrapper& config,
               std::map<std::string, uint32_t> nameToReg,
               TmcFieldHelper& fields, int maxAddr, double tmcFrequency);

    TmcFieldHelper& fields() override { return fields_; }
    const std::map<std::string, uint32_t>& nameToReg() const override
    {
        return nameToReg_;
    }
    const std::string& name() const override { return name_; }
    Task<TmcRegRaw> getRegisterRaw(std::string regName) override;
    Task<void> setRegister(std::string regName, uint32_t value,
                           std::optional<double> printTime) override;
    std::optional<double> tmcFrequency() const override
    {
        return tmcFrequency_;
    }
    Mcu* getMcu() override { return uart_->getMcu(); }

private:
    /// Upstream _do_get_register (no mutex — caller holds it).
    Task<TmcRegRaw> doGetRegister(std::string regName);

    Printer* printer_ = nullptr;
    std::string name_;
    std::map<std::string, uint32_t> nameToReg_;
    TmcFieldHelper& fields_;
    std::optional<std::vector<int>> instanceId_;
    int addr_ = 0;
    std::shared_ptr<TmcUartBitbang> uart_;
    ReactorMutex mutex_;
    std::optional<int64_t> ifcnt_;
    double tmcFrequency_ = 0.;
    bool debugOutput_ = false;
};

// ---------------------------------------------------------------------------
// SPI daisy chain (upstream MCU_TMC_SPI_chain) + per-driver wrapper
// (upstream MCU_TMC_SPI)
// ---------------------------------------------------------------------------

class McuTmcSpiChain {
public:
    McuTmcSpiChain(ConfigWrapper& config, int chainLen);

    int chainLen() const { return chainLen_; }
    ReactorMutex& mutex() { return mutex_; }
    Mcu* getMcu() { return &spi_->getMcu(); }
    std::shared_ptr<McuSpi> getSpi() { return spi_; }

    /// Upstream reg_read(reg, chain_pos).
    Task<TmcRegRaw> regRead(int reg, int chainPos);
    /// Upstream reg_write(reg, val, chain_pos, print_time) — returns the
    /// read-back register value.
    Task<uint32_t> regWrite(int reg, uint32_t val, int chainPos,
                            std::optional<double> printTime);

    /// Upstream taken_chain_positions.
    std::vector<int> takenChainPositions;

private:
    /// Upstream _build_cmd(data, chain_pos).
    std::vector<uint8_t> buildCmd(const std::vector<uint8_t>& data,
                                  int chainPos) const;

    Printer* printer_ = nullptr;
    int chainLen_ = 1;
    ReactorMutex mutex_;
    std::shared_ptr<McuSpi> spi_;
    bool debugOutput_ = false;
};

/// Upstream lookup_tmc_spi_chain(config) -> (chain, chain_pos).
struct TmcSpiChainLookup {
    std::shared_ptr<McuTmcSpiChain> chain;
    int chainPos = 1;
};
TmcSpiChainLookup lookupTmcSpiChain(ConfigWrapper& config);

/// Upstream MCU_TMC_SPI.
class McuTmcSpi : public TmcDevice {
public:
    McuTmcSpi(ConfigWrapper& config,
              std::map<std::string, uint32_t> nameToReg,
              TmcFieldHelper& fields, double tmcFrequency);

    TmcFieldHelper& fields() override { return fields_; }
    const std::map<std::string, uint32_t>& nameToReg() const override
    {
        return nameToReg_;
    }
    const std::string& name() const override { return name_; }
    Task<TmcRegRaw> getRegisterRaw(std::string regName) override;
    Task<void> setRegister(std::string regName, uint32_t value,
                           std::optional<double> printTime) override;
    std::optional<double> tmcFrequency() const override
    {
        return tmcFrequency_;
    }
    Mcu* getMcu() override { return tmcSpi_.chain->getMcu(); }

private:
    Printer* printer_ = nullptr;
    std::string name_;
    std::map<std::string, uint32_t> nameToReg_;
    TmcFieldHelper& fields_;
    TmcSpiChainLookup tmcSpi_;
    double tmcFrequency_ = 0.;
};

// ---------------------------------------------------------------------------
// TMC2660 SPI transport (upstream MCU_TMC2660_SPI)
// ---------------------------------------------------------------------------

class McuTmc2660Spi : public TmcDevice {
public:
    McuTmc2660Spi(ConfigWrapper& config,
                  std::map<std::string, uint32_t> nameToReg,
                  TmcFieldHelper& fields);

    TmcFieldHelper& fields() override { return fields_; }
    const std::map<std::string, uint32_t>& nameToReg() const override
    {
        return nameToReg_;
    }
    const std::string& name() const override { return name_; }
    Task<TmcRegRaw> getRegisterRaw(std::string regName) override;
    Task<void> setRegister(std::string regName, uint32_t value,
                           std::optional<double> printTime) override;
    /// Upstream returns None.
    std::optional<double> tmcFrequency() const override
    {
        return std::nullopt;
    }
    Mcu* getMcu() override { return &spi_->getMcu(); }

private:
    /// Register names in upstream ReadRegisters order (RDSEL index).
    static const std::vector<std::string>& readRegisters();

    Printer* printer_ = nullptr;
    std::string name_;
    ReactorMutex mutex_;
    std::shared_ptr<McuSpi> spi_;
    std::map<std::string, uint32_t> nameToReg_;
    TmcFieldHelper& fields_;
    bool debugOutput_ = false;
};

} // namespace tether::klipper::host
