// Tmc2660.cpp — port of upstream klippy/extras/tmc2660.py (pinned Klipper
// commit ce7002b).  The RDSEL-based SPI transport lives in TmcComm.cpp
// (McuTmc2660Spi).

#include "tether/klipper/host/TmcDriver.hpp"

#include <format>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/TmcField.hpp"

namespace tether::klipper::host {
namespace {

const std::map<std::string, uint32_t>& registers2660()
{
    static const std::map<std::string, uint32_t> kRegisters = {
        {"DRVCONF", 0xE}, {"SGCSCONF", 0xC}, {"SMARTEN", 0xA},
        {"CHOPCONF", 0x8}, {"DRVCTRL", 0x0},
    };
    return kRegisters;
}

const std::vector<std::string>& readRegisters2660()
{
    static const std::vector<std::string> kRead = {
        "READRSP@RDSEL0", "READRSP@RDSEL1", "READRSP@RDSEL2",
    };
    return kRead;
}

const TmcFieldHelper::AllFields& fields2660()
{
    using F = TmcFieldHelper::RegisterFields;
    static const TmcFieldHelper::AllFields kFields = {
        {"DRVCTRL",
         {{"mres", 0x0f}, {"dedge", 0x01 << 8},
          {"intpol", 0x01 << 9}}},
        {"CHOPCONF",
         {{"toff", 0x0f},      {"hstrt", 0x7 << 4},
          {"hend", 0x0f << 7}, {"hdec", 0x03 << 11},
          {"rndtf", 0x01 << 13},{"chm", 0x01 << 14},
          {"tbl", 0x03 << 15}}},
        {"SMARTEN",
         {{"semin", 0x0f},     {"seup", 0x03 << 5},
          {"semax", 0x0f << 8}, {"sedn", 0x03 << 13},
          {"seimin", 0x01 << 15}}},
        {"SGCSCONF",
         {{"cs", 0x1f},        {"sgt", 0x7F << 8},
          {"sfilt", 0x01 << 16}}},
        {"DRVCONF",
         {{"rdsel", 0x03 << 4}, {"vsense", 0x01 << 6},
          {"sdoff", 0x01 << 7}, {"ts2g", 0x03 << 8},
          {"diss2g", 0x01 << 10},{"slpl", 0x03 << 12},
          {"slph", 0x03 << 14}, {"tst", 0x01 << 16}}},
        {"READRSP@RDSEL0",
         {{"stallguard", 0x01 << 4},  {"ot", 0x01 << 5},
          {"otpw", 0x01 << 6},        {"s2ga", 0x01 << 7},
          {"s2gb", 0x01 << 8},        {"ola", 0x01 << 9},
          {"olb", 0x01 << 10},        {"stst", 0x01 << 11},
          {"mstep", 0x3ff << 14}}},
        {"READRSP@RDSEL1",
         {{"stallguard", 0x01 << 4},  {"ot", 0x01 << 5},
          {"otpw", 0x01 << 6},        {"s2ga", 0x01 << 7},
          {"s2gb", 0x01 << 8},        {"ola", 0x01 << 9},
          {"olb", 0x01 << 10},        {"stst", 0x01 << 11},
          {"sg_result", 0x3ff << 14}}},
        {"READRSP@RDSEL2",
         {{"stallguard", 0x01 << 4},  {"ot", 0x01 << 5},
          {"otpw", 0x01 << 6},        {"s2ga", 0x01 << 7},
          {"s2gb", 0x01 << 8},        {"ola", 0x01 << 9},
          {"olb", 0x01 << 10},        {"stst", 0x01 << 11},
          {"se", 0x1f << 14},         {"sg_result@rdsel2", 0x1f << 19}}},
    };
    return kFields;
}

const std::vector<std::string>& signedFields2660()
{
    static const std::vector<std::string> kSigned = {"sgt"};
    return kSigned;
}

std::map<std::string, TmcFieldHelper::Formatter> fields2660Formatters()
{
    auto fmts = tmc2130FieldFormatters();
    using F = TmcFieldHelper::Formatter;
    fmts["chm"] = [](int64_t v) {
        return v ? "1(constant toff)" : "0(spreadCycle)";
    };
    fmts["vsense"] = [](int64_t v) {
        return v ? "1(165mV)" : "0(305mV)";
    };
    fmts["sdoff"] = [](int64_t v) {
        return v ? "1(Step/Dir disabled!)" : "";
    };
    fmts["diss2g"] = [](int64_t v) {
        return v ? "1(Short to GND disabled!)" : "";
    };
    fmts["se"] = [](int64_t v) {
        return v ? std::format("{}", v) : "0(Reset?)";
    };
    return fmts;
}

std::shared_ptr<PrinterObject> loadTmc2660Driver(ConfigWrapper& config)
{
    // Upstream TMC2660.__init__
    auto fields = std::make_shared<TmcFieldHelper>(
        fields2660(), signedFields2660(), fields2660Formatters());
    fields->setField("sdoff", 0); // Access DRVCTRL in step/dir mode
    auto mcuTmc = std::make_shared<McuTmc2660Spi>(config, registers2660(),
                                               *fields);
    // Register commands
    auto currentHelper = std::make_unique<Tmc2660CurrentHelper>(
        config, *mcuTmc, *fields);
    auto driver = std::make_shared<TmcDriver>(
        config, fields, mcuTmc, std::move(currentHelper),
        nullptr, readRegisters2660());

    // CHOPCONF
    TmcFieldHelper& f = *fields;
    f.setConfigField(config, "tbl", 2);
    f.setConfigField(config, "rndtf", 0);
    f.setConfigField(config, "hdec", 0);
    f.setConfigField(config, "chm", 0);
    f.setConfigField(config, "hend", 3);
    f.setConfigField(config, "hstrt", 3);
    f.setConfigField(config, "toff", 4);
    if (!f.getField("chm")) {
        if (f.getField("hstrt") + f.getField("hend") > 15)
            throw ConfigError(
                config.getName() +
                ": driver_HEND + driver_HSTRT must be <= 15");
    }
    // SMARTEN
    f.setConfigField(config, "seimin", 0);
    f.setConfigField(config, "sedn", 0);
    f.setConfigField(config, "semax", 0);
    f.setConfigField(config, "seup", 0);
    f.setConfigField(config, "semin", 0);
    // SGSCONF
    f.setConfigField(config, "sfilt", 0);
    f.setConfigField(config, "sgt", 0);
    // DRVCONF
    f.setConfigField(config, "slph", 0);
    f.setConfigField(config, "slpl", 0);
    f.setConfigField(config, "diss2g", 0);
    f.setConfigField(config, "ts2g", 3);
    return driver;
}

} // namespace

void registerTmc2660Module(ModuleRegistry& registry)
{
    registry.registerModule(
        "tmc2660", ModuleKind::PrefixRequired,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return loadTmc2660Driver(config);
        });
}

} // namespace tether::klipper::host
