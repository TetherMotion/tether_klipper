// TmcField.cpp — port of upstream klippy/extras/tmc.py FieldHelper.

#include "tether/klipper/host/TmcField.hpp"

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>

namespace tether::klipper::host {

TmcFieldHelper::TmcFieldHelper(AllFields allFields,
                               std::vector<std::string> signedFields,
                               std::map<std::string, Formatter>
                                   fieldFormatters)
    : allFields_(std::move(allFields))
    , fieldFormatters_(std::move(fieldFormatters))
{
    for (const auto& sf : signedFields)
        signedFields_[sf] = true;
    for (const auto& [regName, fields] : allFields_)
        for (const auto& [fieldName, mask] : fields)
            fieldToRegister_[fieldName] = regName;
}

std::optional<std::string> TmcFieldHelper::lookupRegister(
    const std::string& fieldName) const
{
    const auto it = fieldToRegister_.find(fieldName);
    if (it == fieldToRegister_.end())
        return std::nullopt;
    return it->second;
}

uint32_t TmcFieldHelper::registerValue(
    const std::string& regName, std::optional<uint32_t> regValue) const
{
    if (regValue.has_value())
        return *regValue;
    for (const auto& [name, val] : registers_)
        if (name == regName)
            return val;
    return 0;
}

void TmcFieldHelper::storeRegister(const std::string& regName,
                                   uint32_t value)
{
    for (auto& [name, val] : registers_) {
        if (name == regName) {
            val = value;
            return;
        }
    }
    registers_.emplace_back(regName, value);
}

int64_t TmcFieldHelper::getField(
    const std::string& fieldName, std::optional<uint32_t> regValue,
    std::optional<std::string> regName) const
{
    std::string rn;
    if (regName.has_value()) {
        rn = *regName;
    } else {
        const auto it = fieldToRegister_.find(fieldName);
        if (it == fieldToRegister_.end())
            throw CommandError("Unknown TMC field '" + fieldName + "'");
        rn = it->second;
    }
    const auto regIt = allFields_.find(rn);
    if (regIt == allFields_.end())
        throw CommandError("Unknown TMC register '" + rn + "'");
    const auto fldIt = regIt->second.find(fieldName);
    if (fldIt == regIt->second.end())
        throw CommandError("Unknown TMC field '" + fieldName +
                           "' in register '" + rn + "'");
    const uint32_t mask = fldIt->second;
    const uint32_t value = registerValue(rn, regValue);
    const uint32_t fieldValue = (value & mask) >> tmcFfs(mask);
    int64_t result = static_cast<int64_t>(fieldValue);
    if (signedFields_.count(fieldName) &&
        (static_cast<uint64_t>(value & mask) << 1) > mask) {
        // Upstream: field_value -= (1 << field_value.bit_length())
        int bits = 0;
        for (uint32_t v = fieldValue; v; v >>= 1)
            ++bits;
        result -= (int64_t{1} << bits);
    }
    return result;
}

uint32_t TmcFieldHelper::setField(
    const std::string& fieldName, int64_t fieldValue,
    std::optional<uint32_t> regValue, std::optional<std::string> regName)
{
    std::string rn;
    if (regName.has_value()) {
        rn = *regName;
    } else {
        const auto it = fieldToRegister_.find(fieldName);
        if (it == fieldToRegister_.end())
            throw CommandError("Unknown TMC field '" + fieldName + "'");
        rn = it->second;
    }
    const auto regIt = allFields_.find(rn);
    if (regIt == allFields_.end())
        throw CommandError("Unknown TMC register '" + rn + "'");
    const auto fldIt = regIt->second.find(fieldName);
    if (fldIt == regIt->second.end())
        throw CommandError("Unknown TMC field '" + fieldName +
                           "' in register '" + rn + "'");
    const uint32_t mask = fldIt->second;
    const uint32_t oldValue = registerValue(rn, regValue);
    const uint32_t newValue =
        (oldValue & ~mask) |
        ((static_cast<uint32_t>(fieldValue) << tmcFfs(mask)) & mask);
    storeRegister(rn, newValue);
    return newValue;
}

void TmcFieldHelper::setConfigField(ConfigWrapper& config,
                                    const std::string& fieldName,
                                    int64_t defaultValue)
{
    // Upstream: config_name = "driver_" + field_name.upper()
    std::string upper = fieldName;
    for (char& c : upper)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    const std::string configName = "driver_" + upper;
    const auto regIt = fieldToRegister_.find(fieldName);
    if (regIt == fieldToRegister_.end())
        throw CommandError("Unknown TMC field '" + fieldName + "'");
    const std::string& rn = regIt->second;
    const auto fldIt = allFields_.at(rn).find(fieldName);
    if (fldIt == allFields_.at(rn).end())
        throw CommandError("Unknown TMC field '" + fieldName + "'");
    const uint32_t mask = fldIt->second;
    const uint32_t maxval = mask >> tmcFfs(mask);
    if (maxval == 1) {
        const auto val = config.getBoolOr(configName, defaultValue != 0);
        setField(fieldName, val.value_or(defaultValue != 0) ? 1 : 0);
    } else if (signedFields_.count(fieldName)) {
        // Upstream minval=-(maxval//2 + 1), maxval=maxval//2 (floor div;
        // maxval is positive so C++ division matches).
        const int64_t minval = -(static_cast<int64_t>(maxval) / 2 + 1);
        const int64_t maxv = static_cast<int64_t>(maxval) / 2;
        const auto val = config.getIntOr(configName, defaultValue, minval,
                                         maxv);
        setField(fieldName, val.value_or(defaultValue));
    } else {
        const auto val = config.getIntOr(
            configName, defaultValue, 0, static_cast<int64_t>(maxval));
        setField(fieldName, val.value_or(defaultValue));
    }
}

std::string TmcFieldHelper::prettyFormat(const std::string& regName,
                                         uint32_t regValue) const
{
    const auto regIt = allFields_.find(regName);
    std::vector<std::pair<uint32_t, std::string>> regFields;
    if (regIt != allFields_.end()) {
        for (const auto& [name, mask] : regIt->second)
            regFields.emplace_back(mask, name);
    }
    // Upstream sorts [(mask, name), ...] — mask first, then name.
    std::sort(regFields.begin(), regFields.end(),
              [](const auto& a, const auto& b) {
                  if (a.first != b.first)
                      return a.first < b.first;
                  return a.second < b.second;
              });
    std::string fields;
    for (const auto& [mask, fieldName] : regFields) {
        const int64_t fieldValue = getField(fieldName, regValue, regName);
        std::string sval;
        const auto fmtIt = fieldFormatters_.find(fieldName);
        if (fmtIt != fieldFormatters_.end())
            sval = fmtIt->second(fieldValue);
        else
            sval = std::to_string(fieldValue);
        if (!sval.empty() && sval != "0")
            fields += " " + fieldName + "=" + sval;
    }
    char buf[64];
    const std::string label = regName + ":";
    std::snprintf(buf, sizeof(buf), "%-11s %08x%s", label.c_str(),
                  regValue, fields.c_str());
    return buf;
}

std::map<std::string, int64_t> TmcFieldHelper::getRegFields(
    const std::string& regName, uint32_t regValue) const
{
    std::map<std::string, int64_t> out;
    const auto regIt = allFields_.find(regName);
    if (regIt == allFields_.end())
        return out;
    for (const auto& [fieldName, mask] : regIt->second)
        out[fieldName] = getField(fieldName, regValue, regName);
    return out;
}

} // namespace tether::klipper::host
