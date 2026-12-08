#pragma once

/**
 * @file TmcField.hpp
 * @brief Port of upstream klippy/extras/tmc.py FieldHelper — TMC register
 * field decode/encode helpers shared by all TMC stepper drivers.
 */

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace tether::klipper::host {

class ConfigWrapper;

/**
 * @brief Upstream tmc.FieldHelper.
 *
 * allFields: register name -> (field name -> bit mask).
 * signedFields: field names decoded as two's-complement signed values.
 * fieldFormatters: field name -> formatter producing the "name=value"
 *   suffix text (empty string or "0" suppresses the field).
 * The `registers` cache preserves upstream OrderedDict insertion order:
 * set_field on a new register appends, on an existing register updates
 * in place.
 */
class TmcFieldHelper {
public:
    using RegisterFields = std::map<std::string, uint32_t>;
    using AllFields = std::map<std::string, RegisterFields>;
    using Formatter = std::function<std::string(int64_t)>;

    TmcFieldHelper(AllFields allFields,
                   std::vector<std::string> signedFields = {},
                   std::map<std::string, Formatter> fieldFormatters = {});

    /// Upstream lookup_register(field_name, default).
    std::optional<std::string> lookupRegister(
        const std::string& fieldName) const;

    /// Upstream get_field(field_name, reg_value=None, reg_name=None).
    int64_t getField(const std::string& fieldName,
                     std::optional<uint32_t> regValue = std::nullopt,
                     std::optional<std::string> regName = std::nullopt) const;

    /// Upstream set_field(field_name, field_value, reg_value=None,
    /// reg_name=None) — updates the registers cache; returns the new
    /// register value.
    uint32_t setField(const std::string& fieldName, int64_t fieldValue,
                      std::optional<uint32_t> regValue = std::nullopt,
                      std::optional<std::string> regName = std::nullopt);

    /// Upstream set_config_field(config, field_name, default).
    /// `default` is the upstream default object; maxval==1 fields read a
    /// boolean (default!=0 selects the fallback polarity).
    void setConfigField(ConfigWrapper& config, const std::string& fieldName,
                        int64_t defaultValue);

    /// Upstream pretty_format(reg_name, reg_value).
    std::string prettyFormat(const std::string& regName,
                             uint32_t regValue) const;

    /// Upstream get_reg_fields(reg_name, reg_value).
    std::map<std::string, int64_t> getRegFields(
        const std::string& regName, uint32_t regValue) const;

    /// Upstream self.all_fields.
    const AllFields& allFields() const { return allFields_; }
    /// Upstream self.registers (ordered: insertion order preserved).
    const std::vector<std::pair<std::string, uint32_t>>& registers()
        const { return registers_; }

private:
    uint32_t registerValue(const std::string& regName,
                           std::optional<uint32_t> regValue) const;
    void storeRegister(const std::string& regName, uint32_t value);

    AllFields allFields_;
    std::map<std::string, bool> signedFields_;
    std::map<std::string, Formatter> fieldFormatters_;
    std::map<std::string, std::string> fieldToRegister_;
    /// OrderedDict equivalent: (reg_name, value) in first-set order.
    std::vector<std::pair<std::string, uint32_t>> registers_;
};

/// Upstream tmc.ffs(mask): index of the lowest set bit.
inline int tmcFfs(uint32_t mask)
{
    return mask ? __builtin_ctz(mask) : 0;
}

} // namespace tether::klipper::host
