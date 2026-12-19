/**
 * @file test_klipper_advanced_probes.cpp
 * @brief Tests for the KLIPPY-065 advanced probe/sensor master ports:
 *        module registration (bltouch, smart_effector, load_cell,
 *        load_cell_probe, probe_eddy_current, angle), shared probe
 *        helpers (advLastWord/advSecondWord, createProbeResult,
 *        lookupZEndstopConfig), trigger_analog fixed-point/digital-filter
 *        helpers, and force_move calcMoveTime.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/AllModules.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ForceMove.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/TriggerAnalog.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace tether::klipper::host {
namespace {

using tether::klipper::host::ConfigError;

// ---------------------------------------------------------------------------
// Module registration
// ---------------------------------------------------------------------------

TEST(AdvancedProbeModules, RegistersAllUpstreamModules)
{
    ModuleRegistry registry;
    registerAdvancedProbeModules(registry);
    for (const char* name :
         {"bltouch", "smart_effector", "load_cell", "load_cell_probe",
          "probe_eddy_current", "angle"})
    {
        const auto* entry = registry.find(name);
        ASSERT_NE(entry, nullptr) << name;
    }
}

TEST(AdvancedProbeModules, ModuleKindsMatchUpstreamLoadConfigShape)
{
    ModuleRegistry registry;
    registerAdvancedProbeModules(registry);
    // Upstream load_config only -> Singleton.
    EXPECT_EQ(registry.find("bltouch")->kind, ModuleKind::Singleton);
    EXPECT_EQ(registry.find("smart_effector")->kind,
              ModuleKind::Singleton);
    EXPECT_EQ(registry.find("load_cell_probe")->kind,
              ModuleKind::Singleton);
    // Upstream load_config_prefix only -> PrefixRequired.
    EXPECT_EQ(registry.find("probe_eddy_current")->kind,
              ModuleKind::PrefixRequired);
    EXPECT_EQ(registry.find("angle")->kind, ModuleKind::PrefixRequired);
    // load_cell.py defines both load_config and load_config_prefix.
    EXPECT_EQ(registry.find("load_cell")->kind, ModuleKind::Support);
    EXPECT_NE(registry.find("load_cell")->loadConfig, nullptr);
    EXPECT_NE(registry.find("load_cell")->loadConfigPrefix, nullptr);
}

TEST(AdvancedProbeModules, AllModulesRegistryIncludesAdvancedProbes)
{
    ModuleRegistry registry;
    registerAllKlipperModules(registry);
    for (const char* name :
         {"bltouch", "smart_effector", "load_cell", "load_cell_probe",
          "probe_eddy_current", "angle"})
    {
        EXPECT_NE(registry.find(name), nullptr) << name;
    }
}

// ---------------------------------------------------------------------------
// Shared helpers (AdvancedProbes.cpp)
// ---------------------------------------------------------------------------

TEST(AdvancedProbeHelpers, LastWord)
{
    EXPECT_EQ(advLastWord("bltouch my_probe"), "my_probe");
    EXPECT_EQ(advLastWord("angle"), "angle");
    EXPECT_EQ(advLastWord("probe_eddy_current eddy"), "eddy");
}

TEST(AdvancedProbeHelpers, SecondWord)
{
    EXPECT_EQ(advSecondWord("bltouch my_probe"), "my_probe");
    EXPECT_EQ(advSecondWord("angle"), "");
    EXPECT_EQ(advSecondWord("a b c"), "b");
}

TEST(AdvancedProbeHelpers, CreateProbeResult)
{
    // Upstream create_probe_result: bed = test + offsets with z sign
    // flipped; test_* echoes the raw test position.
    const Coord testPos{10., 20., 5.};
    const ProbeResult r = createProbeResult(testPos, {1., 2., 3.});
    EXPECT_DOUBLE_EQ(r.bedX, 11.);
    EXPECT_DOUBLE_EQ(r.bedY, 22.);
    EXPECT_DOUBLE_EQ(r.bedZ, 2.); // test_z - z_offset
    EXPECT_DOUBLE_EQ(r.testX, 10.);
    EXPECT_DOUBLE_EQ(r.testY, 20.);
    EXPECT_DOUBLE_EQ(r.testZ, 5.);

    const ProbeResult r0 = createProbeResult(testPos);
    EXPECT_DOUBLE_EQ(r0.bedX, 10.);
    EXPECT_DOUBLE_EQ(r0.bedY, 20.);
    EXPECT_DOUBLE_EQ(r0.bedZ, 5.);
}

TEST(AdvancedProbeHelpers, LookupZEndstopConfig)
{
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[stepper_z]\nposition_endstop = 0\n"
        "[carriage a]\naxis = x\n"
        "[carriage b]\naxis = z\n",
        "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(nullptr, &fc, tracking, "printer");

    // stepper_z wins over carriage sections.
    auto cfg = lookupZEndstopConfig(root);
    ASSERT_TRUE(cfg.has_value());
    EXPECT_EQ(cfg->getName(), "stepper_z");
}

TEST(AdvancedProbeHelpers, LookupZEndstopConfigCarriage)
{
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[carriage a]\naxis = x\n"
        "[carriage b]\naxis = z\n",
        "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(nullptr, &fc, tracking, "printer");

    auto cfg = lookupZEndstopConfig(root);
    ASSERT_TRUE(cfg.has_value());
    EXPECT_EQ(cfg->getName(), "carriage b");
}

TEST(AdvancedProbeHelpers, LookupZEndstopConfigNone)
{
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        "[carriage a]\naxis = x\n", "t");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root(nullptr, &fc, tracking, "printer");
    EXPECT_FALSE(lookupZEndstopConfig(root).has_value());
}

// ---------------------------------------------------------------------------
// trigger_analog fixed-point helpers
// ---------------------------------------------------------------------------

TEST(TriggerAnalogFixedPoint, ToFixed32Scales)
{
    // to_fixed_32(value, frac_bits) = round(value * 2^frac_bits).
    EXPECT_EQ(taToFixed32(1.0, 30), int32_t{1} << 30);
    EXPECT_EQ(taToFixed32(0.5, 30), int32_t{1} << 29);
    EXPECT_EQ(taToFixed32(1.5, 1), 3);
    EXPECT_EQ(taToFixed32(-1.5, 1), -3);
    EXPECT_EQ(taToFixed32(0.0), 0);
}

TEST(TriggerAnalogFixedPoint, ToFixed32Overflow)
{
    // 1.0 * 2^31 exceeds int32 range.
    EXPECT_THROW(taToFixed32(1.0, 31), std::overflow_error);
    EXPECT_THROW(taToFixed32(-1.0, 31), std::overflow_error);
    EXPECT_THROW(taToFixed32(3.0e9), std::overflow_error);
}

TEST(TriggerAnalogFixedPoint, CalcFracBits)
{
    // All-integer values need no fractional bits.
    EXPECT_EQ(taCalcFracBits({1., 2., 3.}), 0);
    EXPECT_EQ(taCalcFracBits({}), 0);
    // Fractional values get the bits needed for Q(31-frac).frac.
    const int bits = taCalcFracBits({0.5});
    EXPECT_GT(bits, 0);
    EXPECT_LE(bits, 31);
    // Result must round-trip without overflow.
    EXPECT_NO_THROW(taToFixed32(0.5, bits));
}

// ---------------------------------------------------------------------------
// TaDigitalFilter (GeneratedSOS-backed butterworth sections)
// ---------------------------------------------------------------------------

TEST(TaDigitalFilter, GeneratedLowpassMatchesEddyTapDesign)
{
    // The eddy-current tap path uses a 25 Hz lowpass at 400 sps, order 4
    // (probe_eddy_current.py DigitalFilter(...).add_lowpass(25., 4)).
    std::string err;
    TaDigitalFilter f(400., [&](const std::string& e) { err = e; });
    f.addLowpass(25., 4);
    EXPECT_TRUE(err.empty());
    EXPECT_EQ(f.getSize(), 2u); // order 4 -> two biquad sections
    const auto& sections = f.getFilterSections();
    // SOS rows are [b0,b1,b2,1,a1,a2]; spot-check against the generated
    // table values (TriggerAnalog.cpp generatedSOS).
    ASSERT_EQ(sections.size(), 2u);
    EXPECT_NEAR(sections[0][0], 0.0009334986129548442, 1e-15);
    EXPECT_NEAR(sections[0][3], 1.0, 1e-15);
    EXPECT_NEAR(sections[0][4], -1.3651172372392975, 1e-12);
    EXPECT_NEAR(sections[1][1], 2.0, 1e-15);
    EXPECT_NEAR(sections[1][4], -1.6117270964574348, 1e-12);
}

TEST(TaDigitalFilter, UnknownDesignReportsConfigError)
{
    std::string err;
    TaDigitalFilter f(400., [&](const std::string& e) { err = e; });
    // No generated SOS entry for lowpass@10Hz -> scipy error path.
    f.addLowpass(10., 4);
    EXPECT_EQ(err, "DigitalFilter require the SciPy module");
    EXPECT_EQ(f.getSize(), 0u);
}

TEST(TaDigitalFilter, AddDerivativeAndNotch)
{
    std::string err;
    TaDigitalFilter f(400., [&](const std::string& e) { err = e; });
    f.addDerivative();
    ASSERT_EQ(f.getSize(), 1u);
    EXPECT_DOUBLE_EQ(f.getFilterSections()[0][0], 1.);
    EXPECT_DOUBLE_EQ(f.getFilterSections()[0][1], -1.);
    // add_notch requires scipy upstream — must report config error.
    f.addNotch(50., 8.);
    EXPECT_EQ(err, "DigitalFilter require the SciPy module");
}

TEST(TaDigitalFilter, InitialStateIsZeros)
{
    TaDigitalFilter f(400., [](const std::string&) {});
    f.addDerivative();
    const auto state = f.getInitialState();
    ASSERT_EQ(state.size(), 1u);
    EXPECT_DOUBLE_EQ(state[0][0], 0.);
    EXPECT_DOUBLE_EQ(state[0][1], 0.);
}

// ---------------------------------------------------------------------------
// force_move calc_move_time (shared with manual_stepper + angle.py)
// ---------------------------------------------------------------------------

TEST(ForceMoveCalcMoveTime, ZeroAccelIsTriangular)
{
    // accel == 0 -> (axis_r, 0, dist/speed, speed)
    const auto [axisR, accelT, cruiseT, cruiseV] =
        calcMoveTime(10., 5., 0.);
    EXPECT_DOUBLE_EQ(axisR, 1.);
    EXPECT_DOUBLE_EQ(accelT, 0.);
    EXPECT_DOUBLE_EQ(cruiseT, 2.);
    EXPECT_DOUBLE_EQ(cruiseV, 5.);
}

TEST(ForceMoveCalcMoveTime, NegativeDistFlipsAxis)
{
    const auto [axisR, accelT, cruiseT, cruiseV] =
        calcMoveTime(-10., 5., 0.);
    EXPECT_DOUBLE_EQ(axisR, -1.);
    EXPECT_DOUBLE_EQ(cruiseT, 2.);
    EXPECT_DOUBLE_EQ(cruiseV, 5.);
}

TEST(ForceMoveCalcMoveTime, TrapezoidWithAccel)
{
    // dist=10, speed=10, accel=5 -> accel_t=2, accel_decel_d=20 > dist
    // so cruise_v is limited by sqrt(dist*accel)=sqrt(50)~7.07.
    const auto [axisR, accelT, cruiseT, cruiseV] =
        calcMoveTime(10., 10., 5.);
    EXPECT_DOUBLE_EQ(axisR, 1.);
    EXPECT_GT(accelT, 0.);
    EXPECT_GE(cruiseT, 0.);
    EXPECT_LE(cruiseV, 10.);
    EXPECT_GT(cruiseV, 0.);
}

} // namespace
} // namespace tether::klipper::host
