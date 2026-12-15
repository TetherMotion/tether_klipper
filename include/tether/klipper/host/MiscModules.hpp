#pragma once

/**
 * @file MiscModules.hpp
 * @brief KLIPPY-068 — host port of the Klipper support/misc modules:
 *        klippy/extras/{canbus_ids,canbus_stats,duplicate_pin_override,
 *        samd_sercom,replicape}.py (pinned Klipper commit
 *        ce7002bedf37e938bb483572949f3703ac6476cb).
 *
 * bus.py itself is already covered by McuSpi.hpp/McuI2c.hpp
 * (MCU_SPI/McuSpi, MCU_SPI_from_config/mcuSpiFromConfig,
 * resolve_bus_name/resolveBusName, MCU_I2C/McuI2c,
 * MCU_I2C_from_config/mcuI2cFromConfig). Its MCU_bus_digital_out helper
 * is ported locally as BusDigitalOut inside display/LcdChips.cpp (the
 * only upstream consumer is the parallel-lcd bus path).
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/McuCommands.hpp"
#include "tether/klipper/host/McuI2c.hpp"
#include "tether/klipper/host/McuSpi.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class ModuleRegistry;
class Mcu;
class Printer;
class Reactor;

// ---------------------------------------------------------------------------
// canbus_ids.py — PrinterCANBus
// ---------------------------------------------------------------------------

/// Upstream NODEID_FIRST.
inline constexpr int kCanbusNodeIdFirst = 4;

/**
 * @brief Upstream canbus_ids.PrinterCANBus — tracks canbus_uuid ->
 * sequential node id assignments (first id = NODEID_FIRST).
 */
class PrinterCANBus : public PrinterObject {
public:
    explicit PrinterCANBus(ConfigWrapper& config);

    /// Upstream add_uuid(config, canbus_uuid, canbus_iface).
    /// canbus_iface is accepted for upstream signature parity (unused
    /// upstream as well).
    int addUuid(ConfigWrapper& config, const std::string& canbusUuid,
                const std::string& canbusIface);
    /// Upstream get_nodeid(canbus_uuid) — throws ConfigError when unknown.
    int getNodeId(const std::string& canbusUuid) const;

private:
    Printer* printer_ = nullptr;
    std::map<std::string, int> ids_;
};

// ---------------------------------------------------------------------------
// canbus_stats.py — PrinterCANBusStats
// ---------------------------------------------------------------------------

/**
 * @brief Upstream canbus_stats.PrinterCANBusStats — '[canbus_stats NAME]'
 * polls get_canbus_status once per second after klippy:connect.
 */
class PrinterCANBusStats : public PrinterObject {
public:
    explicit PrinterCANBusStats(ConfigWrapper& config);
    ~PrinterCANBusStats() override;

    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;
    std::pair<bool, std::string> stats(double eventtime) override;

private:
    void handleConnect();
    void handleShutdown();
    /// Upstream handle_usb_canbus_state.
    void handleUsbCanbusState(const ResponseParams& params);
    /// Upstream query_event — launches the async query coroutine.
    double queryEvent(double eventtime);
    /// Coroutine form of upstream query_event (blocking send upstream).
    Task<void> queryTask(double eventtime);

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    Mcu* mcu_ = nullptr;
    std::optional<McuQueryCommand> getCanbusStatusCmd_;
    // Upstream status dict; nullopt models upstream None.
    std::optional<uint32_t> rxError_, txError_, txRetries_;
    std::optional<uint32_t> busState_;
    /// Upstream bus_state == 'unknown' after klippy:shutdown.
    bool busStateUnknown_ = false;
    TimerHandle queryTimer_;
    Task<void> pendingQuery_;
};

// ---------------------------------------------------------------------------
// duplicate_pin_override.py — PrinterDupPinOverride
// ---------------------------------------------------------------------------

/**
 * @brief Upstream duplicate_pin_override.PrinterDupPinOverride —
 * '[duplicate_pin_override]' exempts listed pins from sharing checks.
 */
class PrinterDupPinOverride : public PrinterObject {
public:
    explicit PrinterDupPinOverride(ConfigWrapper& config);
};

// ---------------------------------------------------------------------------
// samd_sercom.py — SamdSERCOM
// ---------------------------------------------------------------------------

/**
 * @brief Upstream samd_sercom.SamdSERCOM — '[samd_sercom NAME]' emits
 * set_sercom_pin config commands for tx/rx/clk pins on one MCU.
 */
class SamdSERCOM : public PrinterObject {
public:
    explicit SamdSERCOM(ConfigWrapper& config);
};

// ---------------------------------------------------------------------------
// replicape.py — Replicape + pin objects
// ---------------------------------------------------------------------------

/// Upstream replicape constants.
inline constexpr double kReplicapeMaxCurrent = 3.84;
inline constexpr int kReplicapePca9685Bus = 2;
inline constexpr int kReplicapePca9685Address = 0x70;
inline constexpr double kReplicapePca9685CycleTime = 0.001;
inline constexpr double kReplicapePinMinTime = 0.100;

class Replicape;

///
/// Upstream replicape.pca9685_pwm — I2C PWM expander channel exposed as
/// a digital_out/pwm pin (16 channels on the PCA9685 at addr 0x70).
///
class Pca9685Pwm : public PrinterObject, public IPin {
public:
    Pca9685Pwm(Replicape& replicape, int channel,
               const std::string& pinType, const PinParams& pinParams);

    // IPin
    Mcu* getMcu() override { return mcu_; }
    void setupMaxDuration(double maxDuration) override
    {
        maxDuration_ = maxDuration;
    }
    void setupCycleTime(double cycleTime,
                        bool hardwarePwm = false) override;
    void setupStartValue(double startValue,
                         double shutdownValue) override;
    double nextAlignedPrintTime(double printTime,
                                double allowEarly = 0.) override
    {
        (void)allowEarly;
        return printTime;
    }
    void setPwm(double printTime, double value) override;
    void setDigital(double printTime, double value) override
    {
        setPwm(printTime, value != 0. ? 1. : 0.);
    }

    /// Upstream _build_config (registered as MCU config callback).
    void buildConfig();

    int channel() const { return channel_; }

private:
    Replicape* replicape_ = nullptr;
    int channel_ = 0;
    Mcu* mcu_ = nullptr;
    bool invert_ = false;
    double startValue_ = 0., shutdownValue_ = 0.;
    bool isEnable_ = false;
    int64_t lastClock_ = 0;
    double pwmMax_ = 0.;
    int oid_ = 0;
    double cycleTime_ = kReplicapePca9685CycleTime;
    double maxDuration_ = 2.;
    std::optional<McuCommand> setCmd_;
};

///
/// Upstream replicape.ReplicapeDACEnable — virtual stepper enable pin
/// driving a PCA9685 channel at a fixed DAC level.
///
class ReplicapeDacEnable : public PrinterObject, public IPin {
public:
    ReplicapeDacEnable(Replicape& replicape, int channel,
                       const std::string& pinType,
                       const PinParams& pinParams);

    // IPin
    Mcu* getMcu() override { return mcu_; }
    void setupMaxDuration(double maxDuration) override
    {
        pwm_->setupMaxDuration(maxDuration);
    }
    void setupStartValue(double startValue,
                         double shutdownValue) override
    {
        (void)startValue;
        (void)shutdownValue;
        throw PinError("ReplicapeDACEnable does not support "
                       "setup_start_value");
    }
    /// Upstream replicape.ReplicapeDACEnable.set_digital — the inner
    /// pca9685_pwm is created after the invert check (upstream order).
    void setDigital(double printTime, double value) override;
    void setPwm(double printTime, double value) override
    {
        setDigital(printTime, value);
    }

private:
    Mcu* mcu_ = nullptr;
    double dacValue_ = 0.;
    std::unique_ptr<Pca9685Pwm> pwm_;
};

///
/// Upstream replicape.servo_pwm — BeagleBone PRU/eHRPWM servo pin
/// delegated to the host (Linux) MCU's hardware PWM.
///
class ReplicapeServoPwm : public PrinterObject, public IPin {
public:
    ReplicapeServoPwm(Replicape& replicape, const PinParams& pinParams);

    // IPin — all methods delegate to the host-MCU pwm pin object.
    Mcu* getMcu() override;
    void setupMaxDuration(double maxDuration) override;
    void setupCycleTime(double cycleTime,
                        bool hardwarePwm = false) override;
    void setupStartValue(double startValue,
                         double shutdownValue) override;
    double nextAlignedPrintTime(double printTime,
                                double allowEarly = 0.) override;
    void setPwm(double printTime, double value) override;
    void setDigital(double printTime, double value) override;

private:
    Mcu* hostMcu_ = nullptr;
    std::shared_ptr<PrinterObject> mcuPwmObj_;
    IPin* mcuPwm_ = nullptr;
};

///
/// Upstream replicape.Replicape — '[replicape]' BeagleBone Replicape
/// board support: PCA9685 power pins, shift-register stepper DAC
/// enables, and PRU servo pins.  Registers pin chip 'replicape'.
///
class Replicape : public PrinterObject, public IPinChip {
public:
    explicit Replicape(ConfigWrapper& config);
    ~Replicape() override;

    // IPinChip — upstream setup_pin.
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

    /// Upstream note_pwm_start_value (called by Pca9685Pwm).
    void notePwmStartValue(int channel, double startValue,
                           double shutdownValue);
    /// Upstream note_pwm_enable (called via async callback by
    /// Pca9685Pwm::setPwm).
    void notePwmEnable(double printTime, int channel, bool isEnable);

    Mcu* hostMcu() const { return hostMcu_; }
    Printer* printer() const { return printer_; }
    Reactor* reactor() const { return reactor_; }
    /// The virtual global enable pin (digital_out on host_mcu).
    IPin* mcuPwmEnable() const { return mcuPwmEnable_; }
    /// Upstream replicape.stepper_dacs.
    const std::map<int, double>& stepperDacs() const
    {
        return stepperDacs_;
    }

private:
    enum class PinKind { kPca9685, kDacEnable };

    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    Mcu* hostMcu_ = nullptr;
    std::shared_ptr<PrinterObject> enablePinObj_;
    IPin* mcuPwmEnable_ = nullptr;
    /// pin name -> (kind, channel); stepper enables + power pins.
    std::map<std::string, std::pair<PinKind, int>> pins_;
    /// servo name -> shift-register bit index (upstream servo_pins).
    std::map<std::string, int> servoPins_;
    /// stepper port -> shift-register value (enabled/disabled images).
    std::vector<int> srEnabled_, srDisabled_;
    std::map<int, double> stepperDacs_;
    std::map<int, bool> enabledChannels_;
    bool mcuPwmStartValue_ = false;
    bool mcuPwmShutdownValue_ = false;
    double lastPwmEnableTime_ = 0.;
    std::shared_ptr<McuSpi> srSpi_;
};

// ---------------------------------------------------------------------------
// sx1509.py — Sx1509 chip + pin objects
// ---------------------------------------------------------------------------

/// Upstream sx1509 word-register addresses.
namespace sx1509 {
inline constexpr uint8_t kRegReset = 0x7D;
inline constexpr uint8_t kRegClock = 0x1E;
inline constexpr uint8_t kRegMisc = 0x1F;
inline constexpr uint8_t kRegDir = 0x0E;
inline constexpr uint8_t kRegData = 0x10;
inline constexpr uint8_t kRegPullup = 0x06;
inline constexpr uint8_t kRegPulldown = 0x08;
inline constexpr uint8_t kRegInputDisable = 0x00;
inline constexpr uint8_t kRegAnalogDriverEnable = 0x20;
/// Upstream REG_I_ON byte registers, indexed by pin.
const std::vector<uint8_t>& regION();
} // namespace sx1509

class Sx1509;

///
/// Upstream sx1509.SX1509 — I2C GPIO/PWM expander registered as pin
/// chip "sx1509_<name>".  Provides digital_out and hardware-PWM pins
/// named PIN_0..PIN_15.
///
class Sx1509 : public PrinterObject, public IPinChip {
public:
    explicit Sx1509(ConfigWrapper& config);

    // IPinChip — upstream setup_pin.
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) override;

    Mcu* getMcu() { return mcu_; }
    int getOid() const { return oid_; }
    Printer* printer() const { return printer_; }

    /// Upstream handle_connect (klippy:connect).
    void handleConnect();

    /// Upstream clear_bits_in_register / set_bits_in_register /
    /// set_register.
    void clearBitsInRegister(int reg, int bitmask);
    void setBitsInRegister(int reg, int bitmask);
    void setRegister(int reg, int value);
    /// Upstream send_register(reg, print_time) — i2c_write_noack.
    void sendRegister(int reg, double printTime);

private:
    Printer* printer_ = nullptr;
    Reactor* reactor_ = nullptr;
    std::string name_;
    std::shared_ptr<McuI2c> i2c_;
    Mcu* mcu_ = nullptr;
    int oid_ = 0;
    int64_t lastClock_ = 0;
    /// Word registers (16-bit values).
    std::map<int, int> regDict_;
    /// Byte registers (I_ON PWM duty registers).
    std::map<int, int> regIOnDict_;
};

///
/// Upstream sx1509.SX1509_digital_out — bit-banged GPIO pin.
///
class Sx1509DigitalOut : public PrinterObject, public IPin {
public:
    Sx1509DigitalOut(Sx1509& sx1509, const PinParams& pinParams);

    // IPin
    Mcu* getMcu() override { return mcu_; }
    void setupMaxDuration(double maxDuration) override
    {
        maxDuration_ = maxDuration;
    }
    void setupStartValue(double startValue,
                         double shutdownValue) override;
    void setDigital(double printTime, double value) override;
    void setPwm(double printTime, double value) override
    {
        setDigital(printTime, value >= 0.5 ? 1. : 0.);
    }

    /// Upstream _build_config (MCU config callback).
    void buildConfig();

private:
    Sx1509* sx1509_ = nullptr;
    Mcu* mcu_ = nullptr;
    int sxPin_ = 0;
    int bitmask_ = 0;
    bool invert_ = false;
    bool startValue_ = false;
    bool shutdownValue_ = false;
    double maxDuration_ = 2.;
};

///
/// Upstream sx1509.SX1509_pwm — hardware-PWM pin via the I_ON
/// current-sink registers (requires hardware_pwm).
///
class Sx1509Pwm : public PrinterObject, public IPin {
public:
    Sx1509Pwm(Sx1509& sx1509, const PinParams& pinParams);

    // IPin
    Mcu* getMcu() override { return mcu_; }
    void setupMaxDuration(double maxDuration) override
    {
        maxDuration_ = maxDuration;
    }
    void setupCycleTime(double cycleTime,
                        bool hardwarePwm = false) override;
    void setupStartValue(double startValue,
                         double shutdownValue) override;
    double nextAlignedPrintTime(double printTime,
                                double allowEarly = 0.) override
    {
        (void)allowEarly;
        return printTime;
    }
    void setPwm(double printTime, double value) override;
    void setDigital(double printTime, double value) override
    {
        setPwm(printTime, value != 0. ? 1. : 0.);
    }

    /// Upstream _build_config (MCU config callback).
    void buildConfig();

private:
    Sx1509* sx1509_ = nullptr;
    Mcu* mcu_ = nullptr;
    int sxPin_ = 0;
    int bitmask_ = 0;
    int iOnReg_ = 0;
    bool invert_ = false;
    double startValue_ = 0., shutdownValue_ = 0.;
    double maxDuration_ = 2.;
    bool hardwarePwm_ = false;
    double pwmMax_ = 0.;
    double cycleTime_ = 0.;
};

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

/**
 * Registers: canbus_ids (Singleton), canbus_stats (PrefixRequired),
 * duplicate_pin_override (Singleton), samd_sercom (PrefixRequired),
 * replicape (Singleton), sx1509 (PrefixRequired).
 * bus.py needs no registration (helper classes already ported as
 * McuSpi/McuI2c); cs1237.py is a load_cell sensor-type factory exposed
 * separately via CS1237Sensor.hpp.
 */
void registerMiscModules(ModuleRegistry& registry);

} // namespace tether::klipper::host
