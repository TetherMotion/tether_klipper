#pragma once

/**
 * @file Pins.hpp
 * @brief Master pin name handling (KLIPPY-020), porting klippy/pins.py and
 * klippy/extras/board_pins.py: pin description parsing, alias/reservation
 * resolution, command translation, and pin sharing rules.
 */

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/PrinterObject.hpp"

namespace tether::klipper::host {

class Printer;
class ConfigWrapper;
class ModuleRegistry;
class Mcu;

/// Resolved parameters for one pin reference (upstream pin_params dict).
struct PinParams {
    /// Chip object providing setup_pin (an MCU); non-owning.
    class IPinChip* chip = nullptr;
    std::string chipName;   ///< 'mcu' or a named MCU
    std::string pin;        ///< raw pin name on the chip
    int invert = 0;         ///< '!' prefix
    int pullup = 0;         ///< '^'/'~' prefix (-1 for '~')
    /// share_type passed to lookup_pin (empty when unshared).
    std::string shareType;
    /// Upstream pin_params['class']: arbitrary object shared through the
    /// active_pins entry (e.g. MCU_TMC_uart_bitbang, MCU_TMC_SPI_chain).
    /// Non-owning view — the object is owned by whoever set it.
    std::shared_ptr<void> pinClass;
};

/**
 * @brief Chip-side interface implemented by MCU objects: turns resolved
 * PinParams into a typed pin object (endstop/digital_out/pwm/adc/...).
 * Upstream delegates to `chip.setup_pin(pin_type, pin_params)`.
 */
class IPinChip {
public:
    virtual ~IPinChip() = default;
    /// Upstream chip.setup_pin(pin_type, pin_params) -> pin object.
    virtual std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const PinParams& params) = 0;
};

/**
 * @brief Common pin-object interface (KLIPPY-045).  Upstream pin objects
 * (MCU_pwm, MCU_digital_out, MCU_queued_pwm, multi_pin results) are
 * duck-typed: consumers call whichever subset matches the pin type they
 * requested.  This interface unifies those calls; methods a concrete pin
 * does not support upstream raise PinError (upstream AttributeError).
 *
 * setupStartValue/setDigital take doubles so both the PWM (0..1 floats)
 * and digital (0/1) upstream call shapes are covered; digital pins
 * convert with `value != 0` matching upstream `not not value`.
 */
class IPin {
public:
    virtual ~IPin() = default;

    /// Upstream get_mcu.
    virtual Mcu* getMcu() = 0;
    /// Upstream setup_max_duration.
    virtual void setupMaxDuration(double maxDuration) = 0;
    /// Upstream setup_cycle_time(cycle_time, hardware_pwm=False).
    virtual void setupCycleTime(double cycleTime, bool hardwarePwm = false)
    {
        (void)cycleTime;
        (void)hardwarePwm;
        throw PinError("pin does not support cycle time configuration");
    }
    /// Upstream setup_start_value.
    virtual void setupStartValue(double startValue,
                                 double shutdownValue) = 0;
    /// Upstream next_aligned_print_time (software-PWM pins only; default
    /// returns print_time unchanged like upstream multi_pin).
    virtual double nextAlignedPrintTime(double printTime,
                                        double allowEarly = 0.)
    {
        (void)allowEarly;
        return printTime;
    }
    /// Upstream set_pwm.
    virtual void setPwm(double printTime, double value)
    {
        (void)printTime;
        (void)value;
        throw PinError("pin does not support PWM output");
    }
    /// Upstream set_digital.
    virtual void setDigital(double printTime, double value)
    {
        (void)printTime;
        (void)value;
        throw PinError("pin does not support digital output");
    }
};

/// Upstream PinResolver: [board_pins] alias/reservation handling plus the
/// `pin=` command-translation used when building MCU config commands.
class PinResolver {
public:
    explicit PinResolver(bool validateAliases = true)
        : validateAliases_(validateAliases) {}

    /// '<pin>' reservation: pin may not be used/aliased elsewhere.
    void reservePin(const std::string& pin, const std::string& reserveName);
    /// 'alias = pin' or 'alias = <reserved>': alias resolves to pin.
    void aliasPin(const std::string& alias, const std::string& pin);
    /**
     * @brief Upstream update_command: rewrite every ' pin=<name>' token in
     * a command string through the alias table, enforcing alias/reservation
     * rules. Throws PinError on violations.
     */
    std::string updateCommand(const std::string& cmd) const;

private:
    bool validateAliases_;
    std::map<std::string, std::string> reserved_;
    std::map<std::string, std::string> aliases_;
    /// pin_id -> first alias/name seen (upstream active_pins).
    mutable std::map<std::string, std::string> activePins_;
};

/// Upstream PrinterPins — the 'pins' printer object.
class PrinterPins : public PrinterObject {
public:
    PrinterPins() = default;

    /**
     * @brief Upstream parse_pin: split '[^~] [!] [chip:]pin' syntax.
     * @param pinDesc Raw pin description from config.
     * @param canInvert Allow '!' inversion prefix.
     * @param canPullup Allow '^'/'~' pullup prefixes.
     * @throws PinError on unknown chip or invalid characters/whitespace.
     */
    PinParams parsePin(const std::string& pinDesc, bool canInvert = false,
                       bool canPullup = false) const;

    /**
     * @brief Upstream lookup_pin: parse + apply sharing rules.
     * @param shareType Optional share class; pins may be shared only within
     *        the same share_type (or when allow_multi_use covers them).
     */
    PinParams lookupPin(const std::string& pinDesc, bool canInvert = false,
                        bool canPullup = false,
                        const std::optional<std::string>& shareType =
                            std::nullopt);

    /// Upstream setup_pin: resolve then delegate to chip->setup_pin.
    std::shared_ptr<PrinterObject> setupPin(
        const std::string& pinType, const std::string& pinDesc);

    /// Upstream reset_pin_sharing: release a previously looked-up pin.
    void resetPinSharing(const PinParams& params);

    /**
     * @brief Upstream pin_params['class'] access on the shared
     * active_pins entry. getPinClass returns nullptr when unset (or the
     * pin was never looked up / sharing was reset); setPinClass stores
     * the object on the active entry so later lookupPin calls observe it.
     */
    std::shared_ptr<void> getPinClass(const PinParams& params) const;
    void setPinClass(const PinParams& params,
                     std::shared_ptr<void> pinClass);

    /// Upstream get_pin_resolver: resolver for a registered chip.
    PinResolver& getPinResolver(const std::string& chipName);

    /**
     * @brief Upstream register_chip: bind a chip name to an IPinChip.
     * @throws PinError on duplicate chip names.
     */
    void registerChip(const std::string& chipName, IPinChip* chip);

    /// Upstream allow_multi_use_pin: exempt a pin from sharing checks.
    void allowMultiUsePin(const std::string& pinDesc);

private:
    std::unordered_map<std::string, IPinChip*> chips_;
    /// "chip:pin" -> active shared params (upstream active_pins).
    std::unordered_map<std::string, PinParams> activePins_;
    std::unordered_map<std::string, PinResolver> resolvers_;
    std::unordered_map<std::string, bool> allowMultiUse_;
};

/**
 * @brief Upstream extras/board_pins.py PrinterBoardAliases — applies
 * [board_pins] aliases=/aliases_* options to every named MCU's resolver.
 */
class PrinterBoardAliases : public PrinterObject {
public:
    explicit PrinterBoardAliases(ConfigWrapper& config);

private:
    void applyAliases(ConfigWrapper& config, PrinterPins& pins,
                      const std::vector<std::string>& mcuNames);
};

/// Upstream pins.add_printer_objects: register the 'pins' object.
void addPrinterObjectsPins(ConfigWrapper& config);
/// Upstream board_pins module registration (load_config + load_config_prefix).
void registerBoardPinsModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
