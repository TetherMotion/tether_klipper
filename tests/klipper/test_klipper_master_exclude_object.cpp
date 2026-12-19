// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_exclude_object.cpp
 * @brief KLIPPY-067 — master exclude_object parity: object definitions,
 *        exclusion/reset, current-object tracking, the status dict, and
 *        the move-transform wiring, driven over the loopback MCU
 *        fixture so gcode_move/toolhead are the real objects.
 */

#include <gtest/gtest.h>

#include <functional>
#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <variant>
#include <string>
#include <vector>

#include "master_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ExcludeObject.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/UtilityModules.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

std::string config()
{
    return "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
           "[printer]\n"
           "kinematics = cartesian\n"
           "max_velocity = 200\n"
           "max_accel = 2000\n"
           "max_z_velocity = 50\n"
           "max_z_accel = 200\n"
           "[stepper_x]\n"
           "step_pin = mcu:PC0\n"
           "dir_pin = mcu:PC1\n"
           "rotation_distance = 40\n"
           "microsteps = 16\n"
           "full_steps_per_rotation = 200\n"
           "endstop_pin = mcu:PC8\n"
           "position_min = 0\n"
           "position_max = 200\n"
           "position_endstop = 0\n"
           "homing_positive_dir = false\n"
           "homing_speed = 100\n"
           "[stepper_y]\n"
           "step_pin = mcu:PC2\n"
           "dir_pin = mcu:PC3\n"
           "rotation_distance = 40\n"
           "microsteps = 16\n"
           "full_steps_per_rotation = 200\n"
           "endstop_pin = mcu:PC10\n"
           "position_min = 0\n"
           "position_max = 200\n"
           "position_endstop = 0\n"
           "homing_positive_dir = false\n"
           "homing_speed = 100\n"
           "[stepper_z]\n"
           "step_pin = mcu:PC4\n"
           "dir_pin = mcu:PC5\n"
           "rotation_distance = 40\n"
           "microsteps = 16\n"
           "full_steps_per_rotation = 200\n"
           "endstop_pin = mcu:PC12\n"
           "position_min = 0\n"
           "position_max = 200\n"
           "position_endstop = 0\n"
           "homing_positive_dir = false\n"
           "homing_speed = 100\n"
           "[exclude_object]\n";
}

struct Fixture {
    explicit Fixture(
        std::initializer_list<const char*> thExtras = {},
        std::function<void(ModuleRegistry&)> extraModules = {})
        : f(config(), std::move(extraModules))
    {
        registerExcludeObjectModule(f.printer->moduleRegistry());
        toolhead = f.makeToolHead(thExtras);
        auto* gcode = dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get());
        if (!gcode)
            throw std::runtime_error("gcode object missing");
        gcode->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });
        ConfigWrapper root = f.rootSection();
        auto obj = f.printer->loadObject(root, "exclude_object");
        exclude = dynamic_cast<ExcludeObject*>(obj.get());
        f.printer->sendEvent("klippy:ready");
        f.pump(0.01);
    }

    void send(const std::string& cmd)
    {
        dynamic_cast<GcodeDispatch*>(
            f.printer->lookupObject("gcode", nullptr).get())
            ->processCommands({cmd}, false);
    }

    std::string output() const
    {
        std::string s;
        for (const auto& m : out)
            s += m + "|";
        return s;
    }

    StatusMap status() { return exclude->getStatus(f.reactor.monotonic()); }

    /// Numeric StatusValue (CENTER components parse as ints).
    static double num(const StatusValue& v)
    {
        if (const auto* d = std::get_if<double>(&v.data))
            return *d;
        if (const auto* i = std::get_if<int64_t>(&v.data))
            return static_cast<double>(*i);
        return -1.;
    }

    /// Names in a status list field (excluded_objects).
    std::vector<std::string> names(const char* key)
    {
        std::vector<std::string> names;
        StatusMap st = status();
        const auto it = st.items.find(key);
        if (it == st.items.end())
            return names;
        const auto* list =
            std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
        if (!list)
            return names;
        for (const auto& v : (*list)->items)
            if (const auto* s = std::get_if<std::string>(&v.data))
                names.push_back(*s);
        return names;
    }

    /// Object definition names (upstream status["objects"] entries).
    std::vector<std::string> objectNames()
    {
        std::vector<std::string> names;
        StatusMap st = status();
        const auto* list = std::get_if<std::unique_ptr<StatusList>>(
            &st.items.at("objects").data);
        if (!list)
            return names;
        for (const auto& v : (*list)->items) {
            const auto* m = std::get_if<std::unique_ptr<StatusMap>>(&v.data);
            if (!m)
                continue;
            if (const auto* s = std::get_if<std::string>(
                    &(*m)->items.at("name").data))
                names.push_back(*s);
        }
        return names;
    }

    HomingFixture f;
    std::shared_ptr<ToolHead> toolhead;
    ExcludeObject* exclude = nullptr;
    std::vector<std::string> out;
};

} // namespace

TEST(ExcludeObjectMaster, DefineExposeObjectsInStatus)
{
    Fixture fx;
    ASSERT_NE(fx.exclude, nullptr);

    fx.send("EXCLUDE_OBJECT_DEFINE NAME=first CENTER=10,20 "
            "POLYGON=[[0,0],[20,0],[20,40],[0,40]]");
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=second CENTER=50,60");

    // Upstream keeps objects sorted by name.
    // Upstream uppercases names and keeps definitions sorted by name.
    EXPECT_EQ(fx.objectNames(),
              (std::vector<std::string>{"FIRST", "SECOND"}));

    // The definition carries the parsed center/polygon.
    StatusMap st = fx.status();
    const auto* objs =
        std::get_if<std::unique_ptr<StatusList>>(&st.items.at("objects").data);
    ASSERT_NE(objs, nullptr);
    ASSERT_EQ((*objs)->items.size(), 2u);
    const auto* first =
        std::get_if<std::unique_ptr<StatusMap>>(&(*objs)->items[0].data);
    ASSERT_NE(first, nullptr);
    EXPECT_EQ(std::get<std::string>((*first)->items.at("name").data),
              "FIRST");
    ASSERT_TRUE((*first)->items.count("center"));
    const auto* center = std::get_if<std::unique_ptr<StatusList>>(
        &(*first)->items.at("center").data);
    ASSERT_NE(center, nullptr);
    ASSERT_EQ((*center)->items.size(), 2u);
    EXPECT_DOUBLE_EQ(Fixture::num((*center)->items[0]), 10.);
    EXPECT_DOUBLE_EQ(Fixture::num((*center)->items[1]), 20.);
}

TEST(ExcludeObjectMaster, ExcludeAndResetObjects)
{
    Fixture fx;
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=a");
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=b");
    ASSERT_TRUE(fx.names("excluded_objects").empty());

    fx.send("EXCLUDE_OBJECT NAME=a");
    EXPECT_EQ(fx.names("excluded_objects"),
              (std::vector<std::string>{"A"}));

    // Repeated exclusion is a no-op (upstream checks membership).
    fx.send("EXCLUDE_OBJECT NAME=a");
    EXPECT_EQ(fx.names("excluded_objects"),
              (std::vector<std::string>{"A"}));

    fx.send("EXCLUDE_OBJECT NAME=b");
    EXPECT_EQ(fx.names("excluded_objects"),
              (std::vector<std::string>{"A", "B"}));

    // RESET with a name un-excludes just that object.
    fx.send("EXCLUDE_OBJECT NAME=a RESET=1");
    EXPECT_EQ(fx.names("excluded_objects"),
              (std::vector<std::string>{"B"}));

    // Bare RESET clears everything.
    fx.send("EXCLUDE_OBJECT RESET=1");
    EXPECT_TRUE(fx.names("excluded_objects").empty());
}

TEST(ExcludeObjectMaster, CurrentObjectTracksStartAndEnd)
{
    Fixture fx;
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=part");
    fx.send("EXCLUDE_OBJECT_START NAME=part");

    StatusMap st = fx.status();
    ASSERT_TRUE(st.items.count("current_object"));
    EXPECT_EQ(std::get<std::string>(st.items.at("current_object").data),
              "PART");

    fx.send("EXCLUDE_OBJECT_END NAME=part");
    st = fx.status();
    ASSERT_TRUE(st.items.count("current_object"));
    EXPECT_TRUE(std::holds_alternative<std::monostate>(
        st.items.at("current_object").data));
}

TEST(ExcludeObjectMaster, CurrentWithoutObjectIsCommandError)
{
    Fixture fx;
    EXPECT_THROW(fx.send("EXCLUDE_OBJECT CURRENT=1"), CommandError);
}

TEST(ExcludeObjectMaster, ResetFileClearsDefinitionsAndExclusions)
{
    Fixture fx;
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=a");
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=b");
    fx.send("EXCLUDE_OBJECT NAME=a");
    ASSERT_EQ(fx.objectNames().size(), 2u);
    ASSERT_EQ(fx.names("excluded_objects").size(), 1u);

    // Upstream EXCLUDE_OBJECT_DEFINE RESET=1 -> _reset_file.
    fx.send("EXCLUDE_OBJECT_DEFINE RESET=1");
    EXPECT_TRUE(fx.objectNames().empty());
    EXPECT_TRUE(fx.names("excluded_objects").empty());
}

TEST(ExcludeObjectMaster, ListCommandsReportState)
{
    Fixture fx;
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=a CENTER=1,2");
    fx.send("EXCLUDE_OBJECT NAME=a");

    // Upstream prints the (uppercased) names of excluded objects.
    fx.out.clear();
    fx.send("EXCLUDE_OBJECT");
    EXPECT_NE(fx.output().find("A"), std::string::npos)
        << "output was: " << fx.output();

    // ... and of the defined objects.
    fx.out.clear();
    fx.send("EXCLUDE_OBJECT_DEFINE");
    EXPECT_NE(fx.output().find("A"), std::string::npos)
        << "output was: " << fx.output();
}

// ===========================================================================
// Move-transform behaviour — needs a real extruder (E axis) because
// exclusion only activates after initial_extrusion_moves E-delta moves.
// ===========================================================================

namespace {

/// test_sensor factory product: temperature never reported; the extruder
/// only needs min_extrude_temp = 0 to allow moves.
class FakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(std::function<void(double, double)>) override {}
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override { return {0., 0.}; }
};

std::string extruderConfig()
{
    return std::string(
               "\n[extruder]\n"
               "heater_pin = mcu:PB0\n"
               "sensor_type = test_sensor\n"
               "min_temp = 0\n"
               "max_temp = 300\n"
               "control = watermark\n"
               "min_extrude_temp = 0\n"
               "nozzle_diameter = 0.4\n"
               "filament_diameter = 1.75\n"
               "step_pin = mcu:PC13\n"
               "dir_pin = mcu:PC14\n"
               "rotation_distance = 4\n"
               "microsteps = 16\n"
               "full_steps_per_rotation = 200\n");
}

/// cartesianConfig() plus the [exclude_object] section.
std::string moveConfig()
{
    return cartesianConfig() + "\n[exclude_object]\n";
}

/// Real-MCU fixture with an extruder so exclude_object's move transform
/// sees 4-axis [x,y,z,e] positions.
struct MoveFixture {
    MoveFixture()
        : f(moveConfig() + extruderConfig(),
            [](ModuleRegistry& reg) {
                registerHeaterModules(reg);
                registerExcludeObjectModule(reg);
            })
    {
        printer = f.printer.get();
        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });

        ConfigWrapper root0 = f.rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(root0, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [](ConfigWrapper&) {
                return std::make_shared<FakeSensor>();
            });

        // Same load order as the filament fixtures: toolhead, default
        // modules, [extruder], then the test object — all pre-connect.
        ConfigWrapper toolheadCfg = f.section("printer");
        toolhead_ = std::make_shared<ToolHead>(toolheadCfg);
        printer->addObject("toolhead", toolhead_);
        ConfigWrapper root = f.rootSection();
        for (const char* name : {"gcode_move", "homing"})
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        addPrinterObjectsExtruder(root);
        auto obj = printer->loadObject(root, "exclude_object");
        exclude_ = dynamic_cast<ExcludeObject*>(obj.get());
        excludeObj_ = obj;

        f.connectPrinter();
        printer->sendEvent("klippy:ready");
    }

    void send(const std::string& cmd)
    {
        gcode_->processCommands({cmd}, false);
    }

    /// Physical (post-transform) toolhead position.
    std::vector<double> pos() const
    {
        const auto p = toolhead_->getPosition();
        return {p.begin(), p.end()};
    }

    /// Logical position tracked by gcode_move (pre-transform offsets).
    std::vector<double> logicalPos() const
    {
        auto* gm = dynamic_cast<GCodeMove*>(
            printer->lookupObject("gcode_move", nullptr).get());
        StatusMap st = gm->getStatus(f.reactor.monotonic());
        const auto* l = std::get_if<std::unique_ptr<StatusList>>(
            &st.items.at("position").data);
        std::vector<double> out_;
        if (l)
            for (const auto& v : (*l)->items)
                out_.push_back(std::get<double>(v.data));
        return out_;
    }

    std::string homedAxes() const
    {
        auto st = toolhead_->getKinematics()->getStatus(
            f.reactor.monotonic());
        auto it = st.items.find("homed_axes");
        if (it == st.items.end())
            return "";
        if (const auto* s = std::get_if<std::string>(&it->second.data))
            return *s;
        return "";
    }

    void pump(double seconds = 0.05) { f.pump(seconds); }

    HomingFixture f;
    Printer* printer = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::shared_ptr<ToolHead> toolhead_;
    std::shared_ptr<PrinterObject> excludeObj_;
    ExcludeObject* exclude_ = nullptr;
    std::vector<std::string> out;
};

void expectPosNear(const std::vector<double>& actual,
                   const std::vector<double>& expected, double tol = 0.01)
{
    ASSERT_EQ(actual.size(), expected.size());
    for (size_t i = 0; i < actual.size(); ++i)
        EXPECT_NEAR(actual[i], expected[i], tol) << "axis " << i;
}

} // namespace

TEST(ExcludeObjectMoveTransform, SkipsMovesAndCompensatesExtrusion)
{
    MoveFixture fx;
    ASSERT_NE(fx.exclude_, nullptr);

    // Mark axes homed directly (same as the HomingMove unit tests) —
    // the move transform only needs check_move to pass, not a real G28.
    fx.toolhead_->setPosition({0., 0., 0., 0.}, "xyz");
    ASSERT_EQ(fx.homedAxes(), "xyz");

    // Define + exclude object OBJ, then prime the 5-move E tracking
    // window (initial_extrusion_moves) with ordinary extrusion moves.
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=obj CENTER=15,15");
    fx.send("EXCLUDE_OBJECT NAME=obj");
    for (int e = 1; e <= 5; ++e)
        fx.send("G1 E" + std::to_string(e) + " F600");

    // Enter the excluded object: travel+extrusion moves must be dropped
    // entirely — the physical toolhead must not move.
    fx.send("EXCLUDE_OBJECT_START NAME=obj");
    const auto before = fx.pos();
    fx.send("G1 X10 Y10 E6 F3000");
    fx.send("G1 X20 Y20 E8 F3000");
    expectPosNear(fx.pos(), before, 1e-6);
    // ... while the logical position still advances (offsets applied).
    const auto logical = fx.logicalPos();
    ASSERT_GE(logical.size(), 4u);
    EXPECT_NEAR(logical[0], 20., 0.01);
    EXPECT_NEAR(logical[1], 20., 0.01);
    EXPECT_NEAR(logical[3], 8., 0.01);

    // Leaving the object resumes motion; XY offsets clear but the E
    // debt (3mm of skipped extrusion: E5 -> E8) is compensated so the
    // physical extruder only advances by the post-object delta.
    fx.send("EXCLUDE_OBJECT_END NAME=obj");
    fx.send("G1 X30 Y30 E9 F3000");
    fx.pump(0.5);
    const auto after = fx.pos();
    ASSERT_GE(after.size(), 4u);
    EXPECT_NEAR(after[0], 30., 0.01) << "X must reach the target";
    EXPECT_NEAR(after[1], 30., 0.01) << "Y must reach the target";
    EXPECT_NEAR(after[3], 6., 0.01)
        << "physical E = 9 - 3mm skipped extrusion";
}

namespace {

/// MoveFixture variant that also loads tuning_tower (upstream loads it
/// via toolhead's default module list) so the is_active transform checks
/// in exclude_object are exercised.  Needs the real extruder because
/// TUNING_TOWER only reacts to extrusion moves.
struct TuningFixture {
    TuningFixture()
        : f(moveConfig() + extruderConfig(),
             [](ModuleRegistry& reg) {
                 registerHeaterModules(reg);
                 registerUtilityModules(reg);
                 registerExcludeObjectModule(reg);
             })
    {
        printer = f.printer.get();
        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode", nullptr).get());
        gcode_->registerOutputHandler(
            [this](const std::string& m) { out.push_back(m); });

        ConfigWrapper root0 = f.rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(root0, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [](ConfigWrapper&) {
                return std::make_shared<FakeSensor>();
            });

        // Same load order as MoveFixture; tuning_tower joins the
        // toolhead default modules (upstream loads it after the
        // extruder objects, before klippy:connect).
        ConfigWrapper toolheadCfg = f.section("printer");
        toolhead_ = std::make_shared<ToolHead>(toolheadCfg);
        printer->addObject("toolhead", toolhead_);
        ConfigWrapper root = f.rootSection();
        for (const char* name : {"gcode_move", "homing"})
            if (printer->moduleRegistry().hasModule(name))
                printer->loadObject(root, name);
        addPrinterObjectsExtruder(root);
        if (printer->moduleRegistry().hasModule("tuning_tower"))
            printer->loadObject(root, "tuning_tower");
        auto obj = printer->loadObject(root, "exclude_object");
        exclude_ = dynamic_cast<ExcludeObject*>(obj.get());
        excludeObj_ = obj;

        f.connectPrinter();
        printer->sendEvent("klippy:ready");
        f.pump(0.01);

        tower_ = dynamic_cast<TuningTower*>(
            printer->lookupObject("tuning_tower", nullptr).get());
        gcodeMove_ = dynamic_cast<GCodeMove*>(
            printer->lookupObject("gcode_move", nullptr).get());
        if (!tower_ || !gcodeMove_ || !exclude_)
            throw std::runtime_error("tuning/exclude fixture objects "
                                     "missing");
    }

    void send(const std::string& cmd)
    {
        gcode_->processCommands({cmd}, false);
    }

    HomingFixture f;
    Printer* printer = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::shared_ptr<ToolHead> toolhead_;
    std::shared_ptr<PrinterObject> excludeObj_;
    ExcludeObject* exclude_ = nullptr;
    TuningTower* tower_ = nullptr;
    GCodeMove* gcodeMove_ = nullptr;
    std::vector<std::string> out;
    std::vector<std::string> logs;
};

} // namespace

TEST(ExcludeObjectTuningTower, ActiveTowerSkipsTransformRegistration)
{
    TuningFixture fx;
    fx.printer->setLogSink(
        [&fx](const std::string& m) { fx.logs.push_back(m); });

    // Upstream tuning_tower.is_active() becomes true once TUNING_TOWER
    // installs its transform.
    fx.send("TUNING_TOWER COMMAND=ECHO PARAMETER=X FACTOR=1 START=0");
    ASSERT_TRUE(fx.tower_->isActive());
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.tower_));

    // Excluding still works logically (respond + excluded set) but the
    // move transform is NOT installed while the tower is active.
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=part1 CENTER=0,0,0");
    fx.send("EXCLUDE_OBJECT NAME=part1");
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.tower_));
    bool sawSkipLog = false;
    for (const auto& m : fx.logs)
        if (m.find("not being loaded due to Tuning tower") !=
            std::string::npos)
            sawSkipLog = true;
    EXPECT_TRUE(sawSkipLog);
}

TEST(ExcludeObjectTuningTower, UnregisterSkippedWhileTowerActive)
{
    TuningFixture fx;
    fx.printer->setLogSink(
        [&fx](const std::string& m) { fx.logs.push_back(m); });

    // Register the exclude transform first (tower inactive).
    fx.send("EXCLUDE_OBJECT_DEFINE NAME=part1 CENTER=0,0,0");
    fx.send("EXCLUDE_OBJECT NAME=part1");
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.exclude_));

    // Tower takes over the transform head; its normal_transform is the
    // exclude_object transform.
    fx.send("TUNING_TOWER COMMAND=ECHO PARAMETER=X FACTOR=1 START=0");
    ASSERT_TRUE(fx.tower_->isActive());
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.tower_));

    // Upstream _unregister_transform refuses while the tower is active:
    // next_transform_ is kept (stale) and the transform head is
    // untouched.
    fx.send("EXCLUDE_OBJECT_DEFINE RESET=1");
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.tower_));
    bool sawKeepLog = false;
    for (const auto& m : fx.logs)
        if (m.find("was not unregistered because it is not at the head") !=
            std::string::npos)
            sawKeepLog = true;
    EXPECT_TRUE(sawKeepLog);

    // A second TUNING_TOWER ends the previous test and starts a new
    // one; the tower stays the transform head.
    fx.send("TUNING_TOWER COMMAND=ECHO PARAMETER=Y FACTOR=1 START=0");
    ASSERT_TRUE(fx.tower_->isActive());
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.tower_));

    // Drive an extrusion move at a lower Z to trigger end_test
    // (upstream: new z < last_z - CANCEL_Z_DELTA ends the test and
    // restores the captured normal_transform = exclude_object).
    fx.toolhead_->setPosition({0., 0., 0., 0.}, "xyz");
    fx.send("G1 Z5 E1 F3000");
    fx.send("G1 Z1 E2 F3000");
    EXPECT_FALSE(fx.tower_->isActive());
    EXPECT_EQ(fx.gcodeMove_->moveTransform(),
              static_cast<MoveTransform*>(fx.exclude_));

    // Now the tower is inactive, so RESET unregisters for real and the
    // head returns to the toolhead.
    fx.send("EXCLUDE_OBJECT_DEFINE RESET=1");
    EXPECT_EQ(fx.gcodeMove_->moveTransform(), fx.toolhead_.get());
}
