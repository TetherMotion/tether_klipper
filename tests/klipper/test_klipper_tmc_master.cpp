/**
 * @file test_klipper_tmc_master.cpp
 * @brief Unit tests for the master TMC framework (KLIPPY-062):
 *        TmcFieldHelper field decode/encode, the per-driver current
 *        helpers' math, and module registration.  (The pre-existing
 *        test_klipper_tmc_advanced.cpp covers the old klippy facade.)
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TmcComm.hpp"
#include "tether/klipper/host/TmcDriver.hpp"
#include "tether/klipper/host/TmcField.hpp"
#include "tether/klipper/host/Webhooks.hpp"

namespace tether::klipper::host {
namespace {

using AllFields = TmcFieldHelper::AllFields;

// ---------------------------------------------------------------------------
// Fake TmcDevice for current-helper tests (no MCU traffic needed — the
// helpers only touch the fields cache in their constructors).
// ---------------------------------------------------------------------------

class FakeTmcDevice : public TmcDevice {
public:
    explicit FakeTmcDevice(AllFields fields)
        : fields_(std::move(fields))
    {
    }

    TmcFieldHelper& fields() override { return fields_; }
    const std::map<std::string, uint32_t>& nameToReg() const override
    {
        return regs_;
    }
    const std::string& name() const override { return name_; }

    Task<TmcRegRaw> getRegisterRaw(std::string) override
    {
        TmcRegRaw raw;
        raw.data = 0;
        co_return raw;
    }
    Task<uint32_t> getRegister(std::string) override
    {
        co_return readValue_;
    }
    Task<void> setRegister(std::string regName, uint32_t value,
                           std::optional<double>) override
    {
        setCalls_.emplace_back(regName, value);
        co_return;
    }
    std::optional<double> tmcFrequency() const override
    {
        return 12000000.;
    }
    Mcu* getMcu() override { return nullptr; }

    void setReadValue(uint32_t v) { readValue_ = v; }

    const std::vector<std::pair<std::string, uint32_t>>& setCalls() const
    {
        return setCalls_;
    }

private:
    TmcFieldHelper fields_;
    std::map<std::string, uint32_t> regs_ = {
        {"IHOLD_IRUN", 0x10}, {"GLOBALSCALER", 0x0B},
        {"CHOPCONF", 0x6C},   {"DRV_CONF", 0x0A},
        {"SGCSCONF", 0xC},    {"DRVCONF", 0xE},
    };
    std::string name_ = "stepper_x";
    uint32_t readValue_ = 0;
    std::vector<std::pair<std::string, uint32_t>> setCalls_;
};

/// Field tables covering every register the current helpers write.
AllFields fakeFields()
{
    return {
        {"IHOLD_IRUN",
         {{"ihold", 0x1f}, {"irun", 0x1f << 8},
          {"iholddelay", 0x0f << 16}}},
        {"GLOBALSCALER", {{"globalscaler", 0xff}}},
        {"CHOPCONF",
         {{"vsense", 0x01 << 17}, {"mres", 0x0f << 24},
          {"intpol", 0x01 << 28}}},
        {"DRV_CONF", {{"current_range", 0x03}}},
        {"SGCSCONF", {{"cs", 0x1f}, {"sgt", 0x7f << 8}}},
        {"DRVCONF", {{"vsense", 0x01 << 6}, {"rdsel", 0x03 << 4}}},
    };
}

struct ConfigHolder {
    ConfigFile fc;
    ConfigAccessTrackingPtr tracking =
        std::make_shared<ConfigAccessTracking>();
    ConfigWrapper config;

    ConfigHolder(const std::string& text, const std::string& section)
        : fc(ConfigFileReader::buildFileconfig(text, "test"))
        , config(nullptr, &fc, tracking, section)
    {
    }
};

// ---------------------------------------------------------------------------
// TmcFieldHelper
// ---------------------------------------------------------------------------

TEST(TmcFieldHelperTest, GetSetDecode) {
    TmcFieldHelper f({{"REG",
                       {{"a", 0x03}, {"b", 0x1c}, {"wide", 0xff00}}}});
    // set_field returns the new register value and updates the cache.
    const uint32_t v1 = f.setField("a", 2);
    EXPECT_EQ(v1, 0x02);
    const uint32_t v2 = f.setField("b", 3);
    EXPECT_EQ(v2, (3 << 2) | 0x02);
    EXPECT_EQ(f.getField("a"), 2);
    EXPECT_EQ(f.getField("b"), 3);
    // Explicit register value overrides the cache.
    EXPECT_EQ(f.getField("wide", 0x1200), 0x12);
    // Unknown field -> CommandError (upstream KeyError analogue).
    EXPECT_THROW(f.getField("nope"), CommandError);
}

TEST(TmcFieldHelperTest, SignedFieldDecode) {
    TmcFieldHelper f({{"REG", {{"cur", 0x1ff}, {"plain", 0x1ff << 16}}}},
                     {"cur"});
    // 0x1ff as a 9-bit signed value is -1; plain decodes unsigned.
    EXPECT_EQ(f.getField("cur", 0x000001ff), -1);
    // 0x80 has bit 7 set but the 9-bit sign bit (0x100) is clear -> +128.
    EXPECT_EQ(f.getField("cur", 0x00000080), 128);
    EXPECT_EQ(f.getField("cur", 0x00000100), -256);
    EXPECT_EQ(f.getField("plain", 0x01ff0000), 0x1ff);
}

TEST(TmcFieldHelperTest, RegisterOrderPreserved) {
    TmcFieldHelper f({{"R1", {{"x", 0xff}}}, {"R2", {{"y", 0xff}}}});
    f.setField("x", 1);
    f.setField("y", 2);
    f.setField("x", 3);
    const auto& regs = f.registers();
    ASSERT_EQ(regs.size(), 2u);
    EXPECT_EQ(regs[0].first, "R1");
    EXPECT_EQ(regs[0].second, 3);
    EXPECT_EQ(regs[1].first, "R2");
    EXPECT_EQ(regs[1].second, 2);
}

TEST(TmcFieldHelperTest, PrettyFormatUsesFormatter) {
    TmcFieldHelper f(
        {{"REG", {{"flag", 0x1}, {"num", 0x1e}}}}, {},
        {{"flag", [](int64_t v) { return v ? "ON" : ""; }}});
    const std::string s = f.prettyFormat("REG", 0x02);
    EXPECT_NE(s.find("num=1"), std::string::npos);
    // flag==0 -> empty formatter output -> suppressed.
    EXPECT_EQ(s.find("flag="), std::string::npos);
}

TEST(TmcFieldHelperTest, SetConfigField) {
    ConfigHolder cfg("[tmc2130 stepper_x]\ndriver_TOFF = 5\n"
                     "driver_HEND = 9\n",
                     "tmc2130 stepper_x");
    TmcFieldHelper f({{"CHOPCONF",
                       {{"toff", 0x0f}, {"hend", 0x0f << 7}}}});
    f.setConfigField(cfg.config, "toff", 3);
    f.setConfigField(cfg.config, "hend", 7);
    EXPECT_EQ(f.getField("toff"), 5);
    EXPECT_EQ(f.getField("hend"), 9);
    // Boolean (1-bit mask) fields read driver_<NAME> as bool.
    TmcFieldHelper g({{"REG", {{"en", 0x1}}}});
    ConfigHolder cfg2("[tmc2130 stepper_x]\ndriver_EN = true\n",
                      "tmc2130 stepper_x");
    g.setConfigField(cfg2.config, "en", false);
    EXPECT_EQ(g.getField("en"), 1);
}

// ---------------------------------------------------------------------------
// Current helpers
// ---------------------------------------------------------------------------

TEST(TmcCurrentHelperTest, Tmc2130Math) {
    ConfigHolder cfg("[tmc2130 stepper_x]\nrun_current = 0.8\n"
                     "hold_current = 0.5\n",
                     "tmc2130 stepper_x");
    FakeTmcDevice dev(fakeFields());
    Tmc2130CurrentHelper helper(cfg.config, dev, dev.fields());
    const TmcCurrentInfo info = helper.getCurrent();
    EXPECT_NEAR(info.run, 0.8, 0.02);
    ASSERT_TRUE(info.hold.has_value());
    EXPECT_LT(*info.hold, info.run);
    ASSERT_TRUE(info.reqHold.has_value());
    EXPECT_NEAR(*info.reqHold, 0.5, 1e-9);
    EXPECT_NEAR(info.maxCur, 2.0, 1e-9);
    // vsense stays 1 for 0.8A; irun > ihold in the register fields.
    EXPECT_EQ(dev.fields().getField("vsense"), 1);
    EXPECT_GT(dev.fields().getField("irun"), dev.fields().getField("ihold"));
}

TEST(TmcCurrentHelperTest, Tmc2130SetCurrentWritesRegisters) {
    ConfigHolder cfg("[tmc2130 stepper_x]\nrun_current = 0.8\n",
                     "tmc2130 stepper_x");
    FakeTmcDevice dev(fakeFields());
    Tmc2130CurrentHelper helper(cfg.config, dev, dev.fields());
    // Tasks run eagerly; the fake's setRegister completes synchronously.
    auto task = helper.setCurrent(1.0, 0.4, std::nullopt);
    EXPECT_TRUE(task.done());
    const auto& calls = dev.setCalls();
    ASSERT_FALSE(calls.empty());
    // Last write is IHOLD_IRUN (GLOBALSCALER is 2240/5160-only).
    EXPECT_EQ(calls.back().first, "IHOLD_IRUN");
}

TEST(TmcCurrentHelperTest, Tmc5160Math) {
    ConfigHolder cfg("[tmc5160 stepper_y]\nrun_current = 1.0\n",
                     "tmc5160 stepper_y");
    FakeTmcDevice dev(fakeFields());
    Tmc5160CurrentHelper helper(cfg.config, dev, dev.fields());
    const TmcCurrentInfo info = helper.getCurrent();
    EXPECT_NEAR(info.run, 1.0, 0.02);
    EXPECT_NEAR(info.maxCur, 10.0, 1e-9);
    // globalscaler must be nonzero (<256) for this current.
    EXPECT_GT(dev.fields().getField("globalscaler"), 0);
}

TEST(TmcCurrentHelperTest, Tmc2240Math) {
    ConfigHolder cfg("[tmc2240 stepper_z]\nrun_current = 0.5\n",
                     "tmc2240 stepper_z");
    FakeTmcDevice dev(fakeFields());
    Tmc2240CurrentHelper helper(cfg.config, dev, dev.fields());
    const TmcCurrentInfo info = helper.getCurrent();
    EXPECT_NEAR(info.run, 0.5, 0.02);
    // run_current=0.5 selects current_range=0 (KIFS[0]=11750 fits), so
    // max = 11750/rref/sqrt(2) — upstream tmc2240._get_ifs_rms.
    EXPECT_NEAR(info.maxCur, 11750. / 12000. / std::sqrt(2.), 1e-9);
    EXPECT_EQ(dev.fields().getField("current_range"), 0);
}

TEST(TmcCurrentHelperTest, Tmc2660RequiresSenseResistor) {
    // sense_resistor is required upstream (config.getfloat without
    // default) — missing option must throw.
    ConfigHolder cfg("[tmc2660 stepper_w]\nrun_current = 0.7\n",
                     "tmc2660 stepper_w");
    FakeTmcDevice dev(fakeFields());
    EXPECT_THROW(Tmc2660CurrentHelper(cfg.config, dev, dev.fields()),
                 ConfigError);

    ConfigHolder cfg2("[tmc2660 stepper_w]\nrun_current = 0.7\n"
                      "sense_resistor = 0.100\n",
                      "tmc2660 stepper_w");
    FakeTmcDevice dev2(fakeFields());
    Tmc2660CurrentHelper helper(cfg2.config, dev2, dev2.fields());
    const TmcCurrentInfo info = helper.getCurrent();
    EXPECT_NEAR(info.run, 0.7, 0.02);
    EXPECT_NEAR(info.maxCur, 2.4, 1e-9);
    EXPECT_FALSE(info.hold.has_value());
    EXPECT_FALSE(info.reqHold.has_value());
}

// ---------------------------------------------------------------------------
// Stallguard bulk dump endpoint (tmc/stallguard_dump)
// ---------------------------------------------------------------------------

/// Field tables with DRV_STATUS — required for the stallguard dump to
/// activate (upstream returns early without it).
AllFields stallguardFields()
{
    AllFields f = fakeFields();
    f["DRV_STATUS"] = {{"sg_result", 0x3ff}, {"cs_actual", 0x1f << 16}};
    return f;
}

TEST(TmcStallguardDumpTest, RegistersStallguardDumpEndpoint) {
    Reactor reactor;
    StartArgs args;
    Printer printer(reactor, args);
    addEarlyPrinterObjects(printer);
    addEarlyPrinterObjectsWebhooks(printer);

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[tmc2209 stepper_x]\n", "test");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper cfg(&printer, &fc, tracking, "tmc2209 stepper_x");
    FakeTmcDevice dev(stallguardFields());

    TmcStallguardDump dump(cfg, dev);
    EXPECT_TRUE(dump.active());

    auto* wh = dynamic_cast<Webhooks*>(
        printer.lookupObject("webhooks", nullptr).get());
    ASSERT_NE(wh, nullptr);
    const auto names = wh->endpointNames();
    EXPECT_NE(std::find(names.begin(), names.end(), "tmc/stallguard_dump"),
              names.end());
    EXPECT_NO_THROW(wh->getCallback("tmc/stallguard_dump"));

    // The mux key is the stepper name: a different name must raise
    // WebRequestError (upstream mux endpoint miss).
    StatusMap params;
    params.items["name"] = statusString("stepper_y");
    auto resp = wh->handleRequest(nullptr, "tmc/stallguard_dump",
                                  std::move(params), statusInt(1));
    ASSERT_TRUE(resp.has_value());
    ASSERT_TRUE(resp->items.count("error"));
    const auto* err =
        std::get_if<std::unique_ptr<StatusMap>>(&resp->items.at("error").data);
    ASSERT_NE(err, nullptr);
    ASSERT_TRUE((*err)->items.count("error"));
    const auto* kind = std::get_if<std::string>(
        &(*err)->items.at("error").data);
    ASSERT_NE(kind, nullptr);
    EXPECT_EQ(*kind, "WebRequestError");
}

TEST(TmcStallguardDumpTest, NoEndpointWithoutDrvStatus) {
    Reactor reactor;
    StartArgs args;
    Printer printer(reactor, args);
    addEarlyPrinterObjects(printer);
    addEarlyPrinterObjectsWebhooks(printer);

    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[tmc2209 stepper_x]\n", "test");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper cfg(&printer, &fc, tracking, "tmc2209 stepper_x");
    FakeTmcDevice dev(fakeFields());

    TmcStallguardDump dump(cfg, dev);
    EXPECT_FALSE(dump.active());

    auto* wh = dynamic_cast<Webhooks*>(
        printer.lookupObject("webhooks", nullptr).get());
    ASSERT_NE(wh, nullptr);
    const auto names = wh->endpointNames();
    EXPECT_EQ(std::find(names.begin(), names.end(), "tmc/stallguard_dump"),
              names.end());
}

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

TEST(TmcModuleTest, DriversRegisteredAsPrefixModules) {
    ModuleRegistry reg;
    registerTmc2130Module(reg);
    registerTmc2208Module(reg);
    registerTmc2209Module(reg);
    registerTmc2240Module(reg);
    registerTmc2660Module(reg);
    registerTmc5160Module(reg);
    registerTmcCurrentDacModules(reg);
    for (const char* name :
         {"tmc2130", "tmc2208", "tmc2209", "tmc2240", "tmc2660",
          "tmc5160", "ad5206", "dac084S085", "mcp4018", "mcp4451",
          "mcp4728"}) {
        const ModuleRegistry::Entry* e = reg.find(name);
        ASSERT_NE(e, nullptr) << name;
        EXPECT_EQ(e->kind, ModuleKind::PrefixRequired) << name;
        EXPECT_NE(e->loadConfigPrefix, nullptr) << name;
    }
}

// ---------------------------------------------------------------------------
// TMCCommandHelper gcode commands (INIT_TMC / SET_TMC_FIELD /
// SET_TMC_CURRENT / DUMP_TMC) driven through GcodeDispatch against a
// FakeTmcDevice — no MCU traffic required.
// ---------------------------------------------------------------------------

/// fakeFields() plus DRV_STATUS: a readable register for DUMP_TMC.
/// sg_result also activates the stallguard mux endpoint, which is why
/// the fixture registers the webhooks object.
AllFields cmdFields()
{
    AllFields f = fakeFields();
    f["DRV_STATUS"] = {{"sg_result", 0x3ff}, {"cs_actual", 0x1f << 16}};
    return f;
}

struct TmcCmdFixture {
    TmcCmdFixture()
    {
        printer = std::make_unique<Printer>(reactor, args);
        addEarlyPrinterObjects(*printer);
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());

        fc = ConfigFileReader::buildFileconfig(
            "[stepper_enable]\n"
            "\n"
            "[stepper_x]\n"
            "microsteps = 16\n"
            "\n"
            "[tmc2209 stepper_x]\n"
            "run_current = 0.7\n",
            "test");
        tracking = std::make_shared<ConfigAccessTracking>();
        cfg = std::make_unique<ConfigWrapper>(printer.get(), &fc, tracking,
                                              "tmc2209 stepper_x");
        dev = std::make_unique<FakeTmcDevice>(cmdFields());
        current = std::make_unique<Tmc2130CurrentHelper>(*cfg, *dev,
                                                         dev->fields());
        helper = std::make_unique<TmcCommandHelper>(*cfg, *dev, *current);
        helper->setupRegisterDump({"DRV_STATUS"});

        gcode = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        if (!gcode)
            throw std::runtime_error("gcode object missing");
        gcode->registerOutputHandler(
            [this](const std::string& m) { output += m; });
        printer->sendEvent("klippy:ready");
    }

    void send(const std::string& cmd)
    {
        gcode->processCommands({cmd}, false);
    }

    bool wroteRegister(const std::string& regName) const
    {
        for (const auto& [r, v] : dev->setCalls())
            if (r == regName)
                return true;
        return false;
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fc;
    std::shared_ptr<ConfigAccessTracking> tracking;
    std::unique_ptr<ConfigWrapper> cfg;
    std::unique_ptr<FakeTmcDevice> dev;
    std::unique_ptr<Tmc2130CurrentHelper> current;
    std::unique_ptr<TmcCommandHelper> helper;
    GcodeDispatch* gcode = nullptr;
    std::string output;
};

TEST(TmcCommandHelperTest, SetTmcFieldWritesRegister) {
    TmcCmdFixture fx;
    fx.send("SET_TMC_FIELD STEPPER=stepper_x FIELD=IHOLD VALUE=5");
    ASSERT_FALSE(fx.dev->setCalls().empty());
    const auto& [reg, val] = fx.dev->setCalls().back();
    EXPECT_EQ(reg, "IHOLD_IRUN");
    // ihold occupies bits 0-4 of IHOLD_IRUN.
    EXPECT_EQ(val & 0x1f, 5u);
}

TEST(TmcCommandHelperTest, SetTmcFieldValidatesArguments) {
    TmcCmdFixture fx;
    EXPECT_THROW(
        fx.send("SET_TMC_FIELD STEPPER=stepper_x FIELD=NOSUCH VALUE=1"),
        CommandError);
    EXPECT_THROW(
        fx.send("SET_TMC_FIELD STEPPER=stepper_x FIELD=IHOLD"),
        CommandError);
    EXPECT_THROW(fx.send("SET_TMC_FIELD STEPPER=stepper_x FIELD=IHOLD "
                         "VALUE=1 VELOCITY=2"),
                 CommandError);
    EXPECT_TRUE(fx.dev->setCalls().empty());
}

TEST(TmcCommandHelperTest, InitTmcWritesCachedRegisters) {
    TmcCmdFixture fx;
    const size_t before = fx.dev->setCalls().size();
    fx.send("INIT_TMC STEPPER=stepper_x");
    // initRegisters writes every register in the fields cache — the
    // current/microstep helpers populated CHOPCONF + IHOLD_IRUN.
    EXPECT_GT(fx.dev->setCalls().size(), before);
    EXPECT_TRUE(fx.wroteRegister("IHOLD_IRUN"));
    EXPECT_TRUE(fx.wroteRegister("CHOPCONF"));
}

TEST(TmcCommandHelperTest, SetTmcCurrentWritesRunRegister) {
    TmcCmdFixture fx;
    fx.send("SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.7");
    EXPECT_NE(fx.output.find("Run Current: 0.70A"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_TRUE(fx.wroteRegister("IHOLD_IRUN"));
}

TEST(TmcCommandHelperTest, DumpTmcListsRegistersAndQueries) {
    TmcCmdFixture fx;
    fx.dev->setReadValue(0x0000ffff);
    fx.send("DUMP_TMC STEPPER=stepper_x");
    EXPECT_NE(fx.output.find("Write-only registers"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Queried registers"), std::string::npos)
        << "output was: " << fx.output;
    // DRV_STATUS read returns 0xffff: sg_result (mask 0x3ff) decodes
    // to 1023, cs_actual (bits 16-20) decodes to 0 and is omitted.
    EXPECT_NE(fx.output.find("DRV_STATUS: 0000ffff sg_result=1023"),
              std::string::npos)
        << "output was: " << fx.output;
}

TEST(TmcCommandHelperTest, DumpTmcRegisterParamWriteOnly) {
    TmcCmdFixture fx;
    fx.send("DUMP_TMC STEPPER=stepper_x REGISTER=IHOLD_IRUN");
    EXPECT_NE(fx.output.find("IHOLD_IRUN:"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("Queried registers"), std::string::npos)
        << "output was: " << fx.output;
}

TEST(TmcCommandHelperTest, DumpTmcUnknownRegisterReportsError) {
    TmcCmdFixture fx;
    fx.send("DUMP_TMC STEPPER=stepper_x REGISTER=NOSUCH");
    EXPECT_NE(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Unknown register name 'NOSUCH'"),
              std::string::npos)
        << "output was: " << fx.output;
}

} // namespace
} // namespace tether::klipper::host
