// Tmc2208Tables.hpp — the tmc2208 register/field tables, exposed so
// tmc2209.cpp can build on them the same way upstream tmc2209.py does
// (Registers/Fields are copied and extended).
#pragma once

#include <map>
#include <string>
#include <vector>

#include "tether/klipper/host/TmcField.hpp"

namespace tether::klipper::host {

/// Upstream tmc2208.Registers.
std::map<std::string, uint32_t> tmc2208Registers();
/// Upstream tmc2208.ReadRegisters.
std::vector<std::string> tmc2208ReadRegisters();
/// Upstream tmc2208.Fields.
TmcFieldHelper::AllFields tmc2208AllFields();
/// Upstream tmc2208.SignedFields.
const std::vector<std::string>& tmc2208SignedFields();
/// Upstream tmc2208.FieldFormatters (includes the tmc2130 base).
std::map<std::string, TmcFieldHelper::Formatter> tmc2208FieldFormatters();

} // namespace tether::klipper::host
