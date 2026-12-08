// Tmc2208.cpp — port of upstream klippy/extras/tmc2208.py (pinned Klipper
// commit ce7002b).  UART transport lives in TmcComm.cpp
// (McuTmcUart); the register/field tables live in Tmc2208Tables.cpp so
// tmc2209.cpp can extend them like upstream tmc2209.py extends
// tmc2208's module-level tables.
//
// NOTE: upstream Fields is an insertion-ordered dict where the
// "IOIN@TMC220x" table is defined after "IOIN@TMC222x", so
// field_to_register resolves shared field names (sel_a, enn, ms1, ...)
// to the TMC220x variant (last wins).  AllFields is a std::map, which
// sorts "IOIN@TMC220x" BEFORE "IOIN@TMC222x" — the resolved register for
// those shared names differs.  This is immaterial in practice: the only
// consumer is read_translate's get_field("sel_a", val), and sel_a has
// the identical bit mask (0x01 << 8) in both tables.

#include "tether/klipper/host/TmcDriver.hpp"

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/Tmc2208Tables.hpp"
#include "tether/klipper/host/TmcField.hpp"

namespace tether::klipper::host {
namespace {

constexpr double kTmcFrequency = 12000000.;

std::shared_ptr<PrinterObject> loadTmc2208Driver(ConfigWrapper& config)
{
    // Upstream TMC2208.__init__
    auto fields = std::make_shared<TmcFieldHelper>(
        tmc2208AllFields(), tmc2208SignedFields(),
        tmc2208FieldFormatters());
    auto mcuTmc = std::make_shared<McuTmcUart>(
        config, tmc2208Registers(), *fields, 0, kTmcFrequency);
    fields->setField("pdn_disable", 1);
    // Register commands
    auto currentHelper = std::make_unique<Tmc2130CurrentHelper>(
        config, *mcuTmc, *fields);
    auto driver = std::make_shared<TmcDriver>(
        config, fields, mcuTmc, std::move(currentHelper),
        nullptr, tmc2208ReadRegisters(),
        // Upstream TMC2208.read_translate
        [fields](const std::string& regName,
                 uint32_t val) -> std::pair<std::string, uint32_t> {
            if (regName == "IOIN") {
                const int64_t drvType = fields->getField("sel_a", val);
                return {drvType ? "IOIN@TMC220x" : "IOIN@TMC222x",
                        val};
            }
            return {regName, val};
        });
    // Setup basic register values
    fields->setField("mstep_reg_select", 1);
    tmcStealthchopHelper(config, *mcuTmc);
    // Allow other registers to be set from the config
    TmcFieldHelper& f = *fields;
    // GCONF
    f.setConfigField(config, "multistep_filt", 1);
    // CHOPCONF
    f.setConfigField(config, "toff", 3);
    f.setConfigField(config, "hstrt", 5);
    f.setConfigField(config, "hend", 0);
    f.setConfigField(config, "tbl", 2);
    // IHOLDIRUN
    f.setConfigField(config, "iholddelay", 8);
    // PWMCONF
    f.setConfigField(config, "pwm_ofs", 36);
    f.setConfigField(config, "pwm_grad", 14);
    f.setConfigField(config, "pwm_freq", 1);
    f.setConfigField(config, "pwm_autoscale", 1);
    f.setConfigField(config, "pwm_autograd", 1);
    f.setConfigField(config, "freewheel", 0);
    f.setConfigField(config, "pwm_reg", 8);
    f.setConfigField(config, "pwm_lim", 12);
    // TPOWERDOWN
    f.setConfigField(config, "tpowerdown", 20);
    return driver;
}

} // namespace

void registerTmc2208Module(ModuleRegistry& registry)
{
    registry.registerModule(
        "tmc2208", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadTmc2208Driver(config);
        });
}

} // namespace tether::klipper::host
