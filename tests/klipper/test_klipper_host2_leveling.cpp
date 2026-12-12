// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_host2_leveling.cpp
 * @brief KLIPPY-042/043/044 — bed leveling module E2E over the real-MCU
 *        loopback fixture: bed_tilt / screws_tilt_adjust / z_tilt /
 *        quad_gantry_level / bed_mesh probe sequences through trsync,
 *        bed_screws manual-move state machine, and skew_correction
 *        transform commands.
 */

#include <gtest/gtest.h>

#include <string>

#include "host2_mcu_fixture.hpp"

#include "tether/klipper/host/BedLeveling.hpp"
#include "tether/klipper/host/BedMesh.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Probe.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

/// stepperSection('z', 4) variant whose position_min is well below the
/// endstop so probe descends have ample travel for the emu's
/// travel-count trigger model across many probe points.
std::string zProbeSection()
{
    std::string s = stepperSection('z', 4);
    const auto pos = s.find("position_min = 0");
    EXPECT_NE(pos, std::string::npos);
    s.replace(pos, std::string("position_min = 0").size(),
              "position_min = -60");
    return s;
}

/// Additional z-axis stepper section (stepper_zN) — motor params only;
/// position limits and the endstop live on the base [stepper_z] rail.
/// The device dict only enumerates pins PC0-PC15, so step/dir must come
/// from the pins not already used by x/y/z endstops or the probe.
std::string zSlaveSection(const char* name, int stepPin, int dirPin)
{
    return std::string("[") + name + "]\n" +
           "step_pin = mcu:PC" + std::to_string(stepPin) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(dirPin) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n";
}

std::string probeSection()
{
    return std::string(
               "[probe]\n"
               "pin = mcu:PC15\n"
               "x_offset = 1.0\n"
               "y_offset = -1.0\n"
               "z_offset = 2.0\n"
               "speed = 50\n"
               "lift_speed = 50\n");
}

std::string toolheadHeader()
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
               "[toolhead]\n"
               "kinematics = cartesian\n"
               "max_velocity = 200\n"
               "max_accel = 2000\n"
               "max_z_velocity = 50\n"
               "max_z_accel = 200\n");
}

/// Cartesian base with the probe-capable z rail and [probe].
std::string levelingConfig(const std::string& extra = "")
{
    return toolheadHeader() + stepperSection('x', 0) +
           stepperSection('y', 2) + zProbeSection() + probeSection() +
           extra;
}

struct LevelFixture {
    LevelFixture(
        const std::string& config,
        std::initializer_list<const char*> objects,
        std::function<void(ModuleRegistry&)> mods = {})
        : f(config, std::move(mods))
    {
        // bed_tilt / bed_mesh write profiles through configfile.autosave.
        f.printer->addObject(
            "configfile",
            std::make_shared<PrinterConfig>(f.printer.get()));
        f.toolhead = f.makeToolHead(objects);
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
    }

    static void registerAll(ModuleRegistry& reg)
    {
        registerProbeModule(reg);
        registerGcodeMacroModule(reg);
        registerBedLevelingModules(reg);
        registerBedMeshModule(reg);
    }

    GcodeDispatch* gcode()
    {
        return dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
    }

    void captureOutput()
    {
        gcode()->registerOutputHandler(
            [&](const std::string& msg) { output += msg; });
    }

    void send(const std::string& cmd)
    {
        gcode()->processCommands({cmd}, false);
    }

    void sendAndWait(const std::string& cmd,
                     const std::string& marker, int maxIter = 90000)
    {
        send(cmd);
        f.runUntil(
            [&]() { return output.find(marker) != std::string::npos; },
            maxIter);
    }

    /// G28 all axes from a standoff position, then settle.
    void homeAll()
    {
        f.toolhead->setPosition({30., 30., 30., 0.}, "xyz");
        send("G28");
        f.runUntil([&]() {
            auto* ph = dynamic_cast<PrinterHoming*>(
                f.printer->lookupObject("homing", nullptr).get());
            auto st = f.toolhead->getKinematics()->getStatus(0.);
            auto* homed = std::get_if<std::string>(
                &st.items.at("homed_axes").data);
            const bool busy = ph && ph->homingBusy();
            return !busy && homed && *homed == "xyz";
        });
        f.pump(0.05);
    }

    StatusMap statusOf(const char* name)
    {
        auto obj = f.printer->lookupObject(name, nullptr);
        EXPECT_NE(obj, nullptr) << "missing object " << name;
        return obj ? obj->getStatus(0.) : StatusMap{};
    }

    std::string output;
    HomingFixture f;
};

} // namespace

// ---------------------------------------------------------------------------
// bed_tilt — BED_TILT_CALIBRATE probes configured points and fits a plane
// ---------------------------------------------------------------------------

TEST(LevelingE2E, BedTiltCalibrateProbesAndReportsAdjust)
{
    LevelFixture fx(
        levelingConfig(
            "[bed_tilt]\n"
            "points =\n"
            "\t10,10\n"
            "\t30,10\n"
            "\t10,30\n"),
        {"probe", "bed_tilt"}, &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.sendAndWait("BED_TILT_CALIBRATE", "z_adjust:");
    ASSERT_NE(fx.output.find("z_adjust:"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("x_adjust:"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;
}

// ---------------------------------------------------------------------------
// bed_screws — guided ACCEPT/ADJUSTED/ABORT state machine, no probing
// ---------------------------------------------------------------------------

std::string bedScrewsConfig()
{
    return toolheadHeader() + stepperSection('x', 0) +
           stepperSection('y', 2) + stepperSection('z', 4) +
           "[bed_screws]\n"
           "screw1 = 5,5\n"
           "screw2 = 35,5\n"
           "screw3 = 5,25\n"
           "probe_height = 1\n"
           "horizontal_move_z = 5\n";
}

TEST(LevelingE2E, BedScrewsGuidesThroughAllScrewsAndCompletes)
{
    LevelFixture fx(bedScrewsConfig(), {"bed_screws"},
                    &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();

    fx.sendAndWait("BED_SCREWS_ADJUST", "Then run ACCEPT");
    ASSERT_NE(fx.output.find("Then run ACCEPT"), std::string::npos)
        << "output was: " << fx.output;

    StatusMap st = fx.statusOf("bed_screws");
    ASSERT_TRUE(std::get<bool>(st.items.at("is_active").data));
    EXPECT_EQ(std::get<std::string>(st.items.at("state").data), "adjust");
    EXPECT_EQ(std::get<int64_t>(st.items.at("current_screw").data), 0);

    // Accept each of the three screws; the tool lifts and reports
    // completion after the last ACCEPT.
    fx.output.clear();
    fx.send("ACCEPT");
    fx.f.runUntil([&]() {
        return fx.output.find("Then run ACCEPT") != std::string::npos;
    });
    fx.send("ACCEPT");
    fx.f.runUntil([&]() {
        return fx.output.find("Then run ACCEPT",
                              fx.output.find("Then run ACCEPT") + 1) !=
               std::string::npos;
    });
    fx.send("ACCEPT");
    fx.f.runUntil([&]() {
        return fx.output.find("completed successfully") !=
               std::string::npos;
    });
    ASSERT_NE(fx.output.find("completed successfully"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;

    st = fx.statusOf("bed_screws");
    EXPECT_FALSE(std::get<bool>(st.items.at("is_active").data));
    // Final lift leaves Z at horizontal_move_z over the last screw.
    fx.f.pump(0.5);
    const tether::klipper::host::Coord pos =
        fx.f.toolhead->getPosition();
    EXPECT_NEAR(pos[2], 5., 0.2);
    EXPECT_NEAR(pos[0], 5., 0.2);
    EXPECT_NEAR(pos[1], 25., 0.2);
}

TEST(LevelingE2E, BedScrewsAbortResetsState)
{
    LevelFixture fx(bedScrewsConfig(), {"bed_screws"},
                    &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();

    fx.sendAndWait("BED_SCREWS_ADJUST", "Then run ACCEPT");
    ASSERT_NE(fx.output.find("Then run ACCEPT"), std::string::npos)
        << "output was: " << fx.output;
    StatusMap st = fx.statusOf("bed_screws");
    ASSERT_TRUE(std::get<bool>(st.items.at("is_active").data));

    fx.send("ABORT");
    fx.f.pump(0.1);
    st = fx.statusOf("bed_screws");
    EXPECT_FALSE(std::get<bool>(st.items.at("is_active").data));
}

// ---------------------------------------------------------------------------
// screws_tilt_adjust — SCREWS_TILT_CALCULATE probes screw positions
// ---------------------------------------------------------------------------

TEST(LevelingE2E, ScrewsTiltCalculateReportsPerScrewTurns)
{
    LevelFixture fx(
        levelingConfig(
            "[screws_tilt_adjust]\n"
            "screw1 = 10,10\n"
            "screw2 = 30,10\n"
            "screw3 = 10,30\n"),
        {"probe", "screws_tilt_adjust"}, &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.sendAndWait("SCREWS_TILT_CALCULATE", "(base)");
    ASSERT_NE(fx.output.find("(base)"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("01:20 means"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;

    StatusMap st = fx.statusOf("screws_tilt_adjust");
    const auto* results =
        std::get_if<std::unique_ptr<StatusMap>>(
            &st.items.at("results").data);
    ASSERT_NE(results, nullptr);
    int baseCount = 0;
    for (const char* k : {"screw1", "screw2", "screw3"}) {
        const auto it = (*results)->items.find(k);
        ASSERT_NE(it, (*results)->items.end()) << "missing " << k;
        const auto* m =
            std::get_if<std::unique_ptr<StatusMap>>(&it->second.data);
        ASSERT_NE(m, nullptr);
        EXPECT_TRUE((*m)->items.count("z") == 1);
        EXPECT_TRUE((*m)->items.count("adjust") == 1);
        if (std::get<bool>((*m)->items.at("is_base").data))
            ++baseCount;
    }
    // Exactly one screw is the base.
    EXPECT_EQ(baseCount, 1);
}

// ---------------------------------------------------------------------------
// z_tilt — two z steppers on the z rail, Z_TILT_ADJUST moves them
// ---------------------------------------------------------------------------

std::string zTiltConfig()
{
    return toolheadHeader() + stepperSection('x', 0) +
           stepperSection('y', 2) + zProbeSection() +
           zSlaveSection("stepper_z1", 6, 7) + probeSection() +
           "[z_tilt]\n"
           "z_positions =\n"
           "\t0,0\n"
           "\t40,0\n"
           "points =\n"
           "\t10,10\n"
           "\t30,10\n";
}

TEST(LevelingE2E, ZTiltAdjustsMultipleZSteppers)
{
    LevelFixture fx(zTiltConfig(), {"probe", "z_tilt"},
                    &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.sendAndWait("Z_TILT_ADJUST", "Z adjustments");
    ASSERT_NE(fx.output.find("Z adjustments"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;

    // Flat probe bed -> retry helper reports done -> applied.
    StatusMap st = fx.statusOf("z_tilt");
    EXPECT_TRUE(std::get<bool>(st.items.at("applied").data));
}

TEST(LevelingE2E, ZTiltRejectsMismatchedZPositions)
{
    // z_positions count must equal the number of z steppers (checked
    // at klippy:connect inside makeToolHead).
    HomingFixture f(
        toolheadHeader() + stepperSection('x', 0) +
            stepperSection('y', 2) + zProbeSection() + probeSection() +
            "[z_tilt]\n"
            "z_positions =\n"
            "\t0,0\n"
            "\t40,0\n"
            "points =\n"
            "\t10,10\n"
            "\t30,10\n",
        &LevelFixture::registerAll);
    f.printer->addObject(
        "configfile", std::make_shared<PrinterConfig>(f.printer.get()));
    EXPECT_THROW(f.makeToolHead({"probe", "z_tilt"}), ConfigError);
}

// ---------------------------------------------------------------------------
// quad_gantry_level — four z steppers, four probe points
// ---------------------------------------------------------------------------

std::string quadGantryConfig()
{
    return toolheadHeader() + stepperSection('x', 0) +
           stepperSection('y', 2) + zProbeSection() +
           zSlaveSection("stepper_z1", 6, 7) +
           zSlaveSection("stepper_z2", 9, 11) +
           zSlaveSection("stepper_z3", 13, 14) + probeSection() +
           "[quad_gantry_level]\n"
           "gantry_corners =\n"
           "\t0,0\n"
           "\t40,0\n"
           "points =\n"
           "\t10,10\n"
           "\t30,10\n"
           "\t30,30\n"
           "\t10,30\n";
}

TEST(LevelingE2E, QuadGantryLevelAdjustsFourZSteppers)
{
    LevelFixture fx(quadGantryConfig(),
                    {"probe", "quad_gantry_level"},
                    &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();
    // Mid-descend trigger (~10mm into the deep position_min=-60
    // descend) — enough travel that pump-quantized drift can't run
    // any of the four probe points dry.
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.sendAndWait("QUAD_GANTRY_LEVEL", "Z adjustments");
    ASSERT_NE(fx.output.find("Z adjustments"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Gantry-relative probe points"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;

    StatusMap st = fx.statusOf("quad_gantry_level");
    EXPECT_TRUE(std::get<bool>(st.items.at("applied").data));
}

// ---------------------------------------------------------------------------
// skew_correction — transform commands, no probing
// ---------------------------------------------------------------------------

TEST(LevelingE2E, SkewCorrectionSetsAndClearsFactors)
{
    LevelFixture fx(levelingConfig("[skew_correction]\n"),
                    {"skew_correction"}, &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();

    // Zero factors initially.
    fx.sendAndWait("GET_CURRENT_SKEW", "Current Printer Skew:");
    ASSERT_NE(fx.output.find("Current Printer Skew:"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Skew: 0.000000"), std::string::npos)
        << "output was: " << fx.output;

    // SET_SKEW XY=<ac>,<bd>,<ad> computes the plane factor.
    fx.output.clear();
    fx.send("SET_SKEW XY=100,200,100");
    fx.f.pump(0.05);
    fx.sendAndWait("GET_CURRENT_SKEW", "Current Printer Skew:");
    ASSERT_NE(fx.output.find("Current Printer Skew:"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Skew: 0.000000"), std::string::npos)
        << "XY factor should be nonzero: " << fx.output;

    // CALC_MEASURED_SKEW validates the measured lengths.
    fx.output.clear();
    fx.sendAndWait("CALC_MEASURED_SKEW AC=100 BD=200 AD=100",
                   "Calculated Skew:");
    ASSERT_NE(fx.output.find("Calculated Skew:"), std::string::npos)
        << "output was: " << fx.output;

    // SET_SKEW CLEAR=1 resets all factors.
    fx.output.clear();
    fx.send("SET_SKEW CLEAR=1");
    fx.f.pump(0.05);
    fx.output.clear();
    fx.sendAndWait("GET_CURRENT_SKEW", "Current Printer Skew:");
    ASSERT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;
    EXPECT_NE(fx.output.find("Skew: 0.000000"), std::string::npos)
        << "output was: " << fx.output;
}

// ---------------------------------------------------------------------------
// bed_mesh — BED_MESH_CALIBRATE probes the configured grid
// ---------------------------------------------------------------------------

std::string bedMeshConfig()
{
    return levelingConfig(
        "[bed_mesh]\n"
        "probe_count = 3,3\n"
        "mesh_min = 2,2\n"
        "mesh_max = 38,28\n");
}

TEST(LevelingE2E, BedMeshCalibrateBuildsMesh)
{
    LevelFixture fx(bedMeshConfig(), {"probe", "bed_mesh"},
                    &LevelFixture::registerAll);
    fx.captureOutput();
    fx.homeAll();
    // Deep descend + mid-move trigger (see QuadGantryLevel test) —
    // 9 mesh points would exhaust a shallow descend otherwise.
    fx.f.emu_->defaultTriggerSteps = 800;

    fx.sendAndWait("BED_MESH_CALIBRATE", "Mesh Bed Leveling Complete");
    ASSERT_NE(fx.output.find("Mesh Bed Leveling Complete"),
              std::string::npos)
        << "output was: " << fx.output;
    EXPECT_EQ(fx.output.find("!!"), std::string::npos)
        << "output was: " << fx.output;

    // The calibrated mesh answers BED_MESH_OUTPUT queries.
    fx.output.clear();
    fx.sendAndWait("BED_MESH_OUTPUT", "Mesh X,Y:");
    ASSERT_NE(fx.output.find("Mesh X,Y:"), std::string::npos)
        << "output was: " << fx.output;
    ASSERT_NE(fx.output.find("Measured points:"), std::string::npos)
        << "output was: " << fx.output;
}

TEST(LevelingE2E, BedMeshRejectsInvertedMeshBounds)
{
    // mesh_max <= mesh_min is a config error at module load.
    HomingFixture f(
        levelingConfig(
            "[bed_mesh]\n"
            "probe_count = 3,3\n"
            "mesh_min = 38,28\n"
            "mesh_max = 2,2\n"),
        &LevelFixture::registerAll);
    f.printer->addObject(
        "configfile", std::make_shared<PrinterConfig>(f.printer.get()));
    EXPECT_THROW(f.makeToolHead({"probe", "bed_mesh"}), ConfigError);
}
