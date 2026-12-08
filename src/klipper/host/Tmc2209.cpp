// Tmc2209.cpp — port of upstream klippy/extras/tmc2209.py (pinned Klipper
// commit ce7002b).

#include "tether/klipper/host/TmcDriver.hpp"

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/TmcField.hpp"
#include "tether/klipper/host/Tmc2208Tables.hpp"

namespace tether::klipper::host {
namespace {

constexpr double kTmcFrequency = 12000000.;

std::map<std::string, uint32_t> registers2209()
{
    auto regs = tmc2208Registers();
    regs["TCOOLTHRS"] = 0x14;
    regs["COOLCONF"] = 0x42;
    regs["SGTHRS"] = 0x40;
    regs["SG_RESULT"] = 0x41;
    return regs;
}

std::vector<std::string> readRegisters2209()
{
    auto rr = tmc2208ReadRegisters();
    rr.push_back("SG_RESULT");
    return rr;
}

TmcFieldHelper::AllFields fields2209()
{
    auto fields = tmc2208AllFields();
    using F = TmcFieldHelper::RegisterFields;
    fields["COOLCONF"] = {
        {"semin", 0x0F << 0}, {"seup", 0x03 << 5},
        {"semax", 0x0F << 8}, {"sedn", 0x03 << 13},
        {"seimin", 0x01 << 15}};
    // tmc2208.SignedFields applies (cur_a, cur_b, pwm_scale_auto)
    fields["IOIN"] = {
        {"enn", 0x01 << 0},       {"ms1", 0x01 << 2},
        {"ms2", 0x01 << 3},       {"diag", 0x01 << 4},
        {"pdn_uart", 0x01 << 6},  {"step", 0x01 << 7},
        {"spread_en", 0x01 << 8}, {"dir", 0x01 << 9},
        {"version", 0xff << 24}};
    fields["SGTHRS"] = {{"sgthrs", 0xFF << 0}};
    fields["SG_RESULT"] = {{"sg_result", 0x3FF << 0}};
    fields["TCOOLTHRS"] = {{"tcoolthrs", 0xfffff}};
    return fields;
}

std::shared_ptr<PrinterObject> loadTmc2209Driver(ConfigWrapper& config)
{
    // Upstream TMC2209.__init__
    auto fields = std::make_shared<TmcFieldHelper>(
        fields2209(), tmc2208SignedFields(), tmc2208FieldFormatters());
    auto mcuTmc = std::make_shared<McuTmcUart>(
        config, registers2209(), *fields, 3, kTmcFrequency);
    fields->setField("pdn_disable", 1);
    // Avoid tx errors on shared uart
    fields->setField("senddelay", 2);
    // Allow virtual pins to be created
    auto virtualPin =
        std::make_shared<TmcVirtualPinHelper>(config, *mcuTmc);
    // Register commands
    auto currentHelper = std::make_unique<Tmc2130CurrentHelper>(
        config, *mcuTmc, *fields);
    auto driver = std::make_shared<TmcDriver>(
        config, fields, mcuTmc, std::move(currentHelper), virtualPin,
        readRegisters2209());
    // Setup basic register values
    fields->setField("mstep_reg_select", 1);
    tmcStealthchopHelper(config, *mcuTmc);
    tmcVcoolthrsHelper(config, *mcuTmc);
    // Allow other registers to be set from the config
    TmcFieldHelper& f = *fields;
    // GCONF
    f.setConfigField(config, "multistep_filt", 1);
    // CHOPCONF
    f.setConfigField(config, "toff", 3);
    f.setConfigField(config, "hstrt", 5);
    f.setConfigField(config, "hend", 0);
    f.setConfigField(config, "tbl", 2);
    // COOLCONF
    f.setConfigField(config, "semin", 0);
    f.setConfigField(config, "seup", 0);
    f.setConfigField(config, "semax", 0);
    f.setConfigField(config, "sedn", 0);
    f.setConfigField(config, "seimin", 0);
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
    // SGTHRS
    f.setConfigField(config, "sgthrs", 0);
    return driver;
}

} // namespace

void registerTmc2209Module(ModuleRegistry& registry)
{
    registry.registerModule(
        "tmc2209", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadTmc2209Driver(config);
        });
}

} // namespace tether::klipper::host
