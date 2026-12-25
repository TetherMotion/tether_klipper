// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_gcode_move.cpp
 * @brief Tests for KLIPPY-034 — klippy/extras/gcode_move.py port:
 *        absolute/relative positioning (G90/G91), units (G20/G21),
 *        extrude modes (M82/M83), G92, M220/M221 factors,
 *        SET_GCODE_OFFSET, SAVE/RESTORE_GCODE_STATE, M114,
 *        GET_POSITION, the move-transform hook, and the
 *        toolhead/homing event handlers.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/FirmwareRetraction.hpp"
#include "tether/klipper/host/GcodeArcs.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

constexpr double kFreq = 1.0e6;

/// Deterministic clock sync (same pattern as the extruder tests).
class FakeSync : public McuClockSync {
public:
    explicit FakeSync(Reactor& reactor) : McuClockSync(reactor) {}

    double t0 = 0.;

    int64_t printTimeToClock(double printTime) const override
    {
        return static_cast<int64_t>(printTime * kFreq);
    }
    double clockToPrintTime(int64_t clock) const override
    {
        return static_cast<double>(clock) / kFreq;
    }
    int64_t getClock(double eventtime) const override
    {
        return static_cast<int64_t>((eventtime - t0) * kFreq);
    }
    double estimateClockSystime(int64_t reqclock) const override
    {
        return t0 + static_cast<double>(reqclock) / kFreq;
    }
    double estimatedPrintTime(double eventtime) const override
    {
        return eventtime - t0;
    }
    int64_t clock32ToClock64(uint32_t clock32) const override
    {
        return clock32;
    }
    std::pair<double, double> calibrateClock(double,
                                             double) override
    {
        return {0., kFreq};
    }
};

/// Controllable temperature sensor for the `test_sensor` factory.
class FakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(std::function<void(double, double)>) override {}
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override
    {
        return {temp_, 0.};
    }
    double temp_ = 0.;
};

std::string stepperSection(char axis, int pinBase)
{
    return std::string("[stepper_") + axis + "]\n" +
           "step_pin = mcu:PC" + std::to_string(pinBase) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(pinBase + 1) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n" +
           "endstop_pin = mcu:PC" + std::to_string(pinBase + 8) + "\n" +
           "position_min = 0\n" +
           "position_max = 200\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n";
}

std::string cartesianConfig(bool withExtruder = true)
{
    std::string cfg =
        std::string(
            "[mcu]\nserial = /tmp/klipper_gcode_move_test\n\n"
            "[printer]\n"
            "kinematics = cartesian\n"
            "max_velocity = 100\n"
            "max_accel = 1000\n"
            "max_z_velocity = 10\n"
            "max_z_accel = 100\n"
            "[gcode_move]\n") +
        stepperSection('x', 0) + stepperSection('y', 2) +
        stepperSection('z', 4);
    if (withExtruder) {
        cfg +=
            "[extruder]\n"
            "heater_pin = mcu:PC14\n"
            "sensor_type = test_sensor\n"
            "min_temp = 0\n"
            "max_temp = 300\n"
            "control = watermark\n"
            "min_extrude_temp = 170\n"
            "nozzle_diameter = 0.4\n"
            "filament_diameter = 1.75\n"
            "step_pin = mcu:PC15\n"
            "dir_pin = mcu:PC16\n"
            "rotation_distance = 4\n"
            "microsteps = 16\n"
            "full_steps_per_rotation = 200\n";
    }
    return cfg;
}

/// Cartesian config with CNC rapid-motion enabled (ticket #72).
std::string rapidConfig()
{
    std::string cfg = cartesianConfig();
    const std::string needle = "[gcode_move]\n";
    const auto pos = cfg.find(needle);
    if (pos != std::string::npos)
        cfg.insert(pos + needle.size(),
                   "g0_rapid = true\nrapid_velocity = 100\n");
    return cfg;
}

struct GmFixture {
    explicit GmFixture(const std::string& config,
                       bool withExtruder = true)
    {
        args.debugoutput = "/tmp/klipper_gcode_move_dbg";
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerHeaterModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerGcodeArcsModule(printer->moduleRegistry());
        registerFirmwareRetractionModule(printer->moduleRegistry());

        fileconfig_ =
            ConfigFileReader::buildFileconfig(config, "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        ConfigWrapper mcuCfg(printer.get(), &fileconfig_, tracking_,
                             "mcu");
        transport_ =
            std::make_shared<transport::LoopbackTransport>();
        sync_ = std::make_shared<FakeSync>(reactor);
        sync_->t0 = reactor.monotonic();
        mcu_ = std::make_shared<Mcu>(mcuCfg, sync_, transport_);
        printer->addObject("mcu", mcu_);

        ConfigWrapper rootCfg = rootSection();
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(rootCfg, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [](ConfigWrapper&) {
                return std::make_shared<FakeSensor>();
            });

        addPrinterObjectsToolhead(rootCfg);
        toolhead_ = std::dynamic_pointer_cast<ToolHead>(
            printer->lookupObject("toolhead"));
        if (!toolhead_)
            throw std::runtime_error("toolhead missing");

        // addPrinterObjectsToolhead loads [extruder] sections itself
        // (upstream toolhead.add_printer_objects →
        // kinematics.extruder.add_printer_objects).
        (void)withExtruder;

        gm_ = std::dynamic_pointer_cast<GCodeMove>(
            printer->loadObject(rootCfg, "gcode_move"));
        if (!gm_)
            throw std::runtime_error("gcode_move missing");

        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode").get());
        gcode_->registerOutputHandler(
            [this](const std::string& msg) { out += msg; });

        // Mark XYZ homed so cartesian check_move accepts moves
        // (upstream requires homing before motion; KLIPPY-035 brings
        // the real homing module).
        toolhead_->setPosition(Coord{0., 0., 0., 0.}, "xyz");
    }

    ConfigWrapper rootSection()
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             "printer");
    }

    void ready() { printer->sendEvent("klippy:ready"); }
    void run(const std::string& line)
    {
        gcode_->processCommands({line});
    }
    void run(const std::initializer_list<const char*>& lines)
    {
        std::vector<std::string> v;
        for (auto* l : lines)
            v.emplace_back(l);
        gcode_->processCommands(v);
    }

    std::shared_ptr<ToolHead> toolhead_;
    std::shared_ptr<GCodeMove> gm_;
    GcodeDispatch* gcode_ = nullptr;
    std::string out;
    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<FakeSync> sync_;
    std::shared_ptr<Mcu> mcu_;
    std::shared_ptr<transport::LoopbackTransport> transport_;
};

const double* statusNum(StatusMap& st, const char* key)
{
    auto it = st.items.find(key);
    if (it == st.items.end())
        return nullptr;
    return std::get_if<double>(&it->second.data);
}

const bool* statusBoolVal(StatusMap& st, const char* key)
{
    auto it = st.items.find(key);
    if (it == st.items.end())
        return nullptr;
    return std::get_if<bool>(&it->second.data);
}

const StatusList* statusListVal(StatusMap& st, const char* key)
{
    auto it = st.items.find(key);
    if (it == st.items.end())
        return nullptr;
    const auto* p =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    return p ? p->get() : nullptr;
}

const double listAt(const StatusList& l, size_t i)
{
    const auto* v = std::get_if<double>(&l.items[i].data);
    return v ? *v : -999.;
}

} // namespace

// ---------------------------------------------------------------------------
// Absolute / relative positioning
// ---------------------------------------------------------------------------

TEST(GcodeMove, AbsoluteMovesUpdateLastPosition)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 X10 Y20 F6000"});
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 10.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[1], 20.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[2], 0.);
    EXPECT_DOUBLE_EQ(f.gm_->speed(), 100.); // 6000 * 1/60
}

TEST(GcodeMove, RelativeMovesAccumulate)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 X10 Y20", "G91", "G1 X5 Z2"});
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 15.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[1], 20.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[2], 2.);
    f.run("G90");
    f.run("G1 X1");
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 1.);
}

TEST(GcodeMove, G0AliasesG1)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("G0 X7");
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 7.);
}

TEST(GcodeMove, G0RapidTraversesAtRapidVelocity)
{
    GmFixture f(rapidConfig());
    f.ready();
    // printTime materializes one move behind in this port (the first
    // move does not advance it at all), so every duration is measured
    // from the print-time delta when the FOLLOWING move queues.
    // m2 runs at the modal 10 mm/s feedrate, m3 is the rapid.
    f.run("G1 X50 F600");              // m1: priming move
    f.run("G1 X0 F600");               // m2: feedrate move
    const double pt2 = f.toolhead_->printTime();
    f.run("G0 X50");                   // m3: rapid move
    const double pt3 = f.toolhead_->printTime();
    f.run("G1 X0.1 F600");             // m4: materializes m3
    const double pt4 = f.toolhead_->printTime();

    const double feedDuration = pt3 - pt2;    // m2 duration
    const double rapidDuration = pt4 - pt3;   // m3 duration
    // 50 mm at 10 mm/s dominates accel: several seconds.
    EXPECT_GT(feedDuration, 3.);
    // 50 mm at 100 mm/s rapid with 1000 mm/s^2 accel: ~0.6 s.
    EXPECT_LT(rapidDuration, 1.5);
    EXPECT_GT(rapidDuration, 0.3);
    EXPECT_LT(rapidDuration, feedDuration / 2.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 0.1);
}

TEST(GcodeMove, G0RapidRejectsExtrusion)
{
    GmFixture f(rapidConfig());
    f.ready();
    f.out.clear();
    const double eBefore = f.gm_->lastPosition().size() > 3
                               ? f.gm_->lastPosition()[3]
                               : 0.;
    f.run("G0 X5 E1");
    EXPECT_NE(f.out.find("Extrusion during G0 rapid move"),
              std::string::npos);
    // Rejected before any state mutation: neither X nor E moved.
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 0.);
    if (f.gm_->lastPosition().size() > 3)
        EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[3], eBefore);
}

TEST(GcodeMove, G0RapidOffKeepsFeedrateSemantics)
{
    // Without g0_rapid, G0 stays a byte-compatible G1 alias: the very
    // same program must take the slow feedrate path.
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("G1 X50 F600");              // priming move
    f.run("G0 X0 F600");               // measured move (G0 alias)
    const double pt2 = f.toolhead_->printTime();
    // printTime advances on backend window emission, which small moves
    // never trigger — the trailing move must be substantial.
    f.run("G1 X50 F600");
    const double duration = f.toolhead_->printTime() - pt2;
    EXPECT_GT(duration, 3.);
}

TEST(GcodeMove, CommandsGatedBeforeReady)
{
    GmFixture f(cartesianConfig());
    f.out.clear();
    f.run("G1 X5");
    EXPECT_TRUE(f.out.find("!!") != std::string::npos
                || f.out.find("Unknown") != std::string::npos);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 0.);
    f.ready();
    f.run("G1 X5");
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 5.);
}

TEST(GcodeMove, G20ReportsUnsupported)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.out.clear();
    f.run("G20");
    EXPECT_NE(f.out.find("G20"), std::string::npos);
    f.run("G21"); // accepted silently
}

// ---------------------------------------------------------------------------
// G92 / coordinate offsets
// ---------------------------------------------------------------------------

TEST(GcodeMove, G92SetsBasePosition)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 X10 Y20", "G92 X5 Y25"});
    // base = last - offset
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[0], 5.);
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[1], -5.);
    // gcode_position = last - base = offset
    auto st = f.gm_->getStatus(0.);
    const StatusList* gp = statusListVal(st, "gcode_position");
    ASSERT_NE(gp, nullptr);
    EXPECT_DOUBLE_EQ(listAt(*gp, 0), 5.);
    EXPECT_DOUBLE_EQ(listAt(*gp, 1), 25.);
}

TEST(GcodeMove, G92NoArgsCopiesLastToBase)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 X10 Y20 Z3", "G92"});
    for (int i = 0; i < 3; ++i)
        EXPECT_DOUBLE_EQ(f.gm_->basePosition()[i],
                         f.gm_->lastPosition()[i]);
}

// ---------------------------------------------------------------------------
// Extrude modes / factors
// ---------------------------------------------------------------------------

TEST(GcodeMove, M82M83ExtrudeModes)
{
    GmFixture f(cartesianConfig());
    f.ready();
    // M83 relative: E5 accumulates
    f.run({"M83", "G1 E5"});
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[3], 5.);
    f.run("G1 E2");
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[3], 7.);
    // M82 absolute: E10 sets absolute
    f.run({"M82", "G1 E10"});
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[3], 10.);
}

TEST(GcodeMove, M221ScalesExtrusion)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 E10", "M221 S50"});
    // extrude_factor 0.5; base adjusted so gcode pos stays continuous
    EXPECT_DOUBLE_EQ(f.gm_->extrudeFactor(), 0.5);
    // relative E2 now adds 2*0.5=1 to last position
    f.run({"M83", "G1 E2"});
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[3], 11.);
}

TEST(GcodeMove, M220SpeedFactor)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("M220 S50");
    EXPECT_DOUBLE_EQ(f.gm_->speedFactor(), 50. / 6000.);
    // getGcodeSpeed preserved: speed/speedFactor == 1500
    auto st = f.gm_->getStatus(0.);
    EXPECT_DOUBLE_EQ(*statusNum(st, "speed"), 1500.);
    EXPECT_DOUBLE_EQ(*statusNum(st, "speed_factor"), 0.5);
    f.run("G1 F3000");
    EXPECT_DOUBLE_EQ(f.gm_->speed(), 25.);
}

// ---------------------------------------------------------------------------
// SET_GCODE_OFFSET / SAVE/RESTORE state
// ---------------------------------------------------------------------------

TEST(GcodeMove, SetGcodeOffset)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 X10", "SET_GCODE_OFFSET X=20 Y_ADJUST=5 MOVE=1 "
                    "MOVE_SPEED=100"});
    // X offset 20 (delta vs homing 0): base[0]=0+20, last[0]=10+20=30
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[0], 20.);
    EXPECT_DOUBLE_EQ(f.gm_->homingPosition()[0], 20.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 30.);
    // Y_ADJUST adds homing_position (0) -> offset 5
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[1], 5.);
    EXPECT_DOUBLE_EQ(f.gm_->homingPosition()[1], 5.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[1], 5.);
}

TEST(GcodeMove, SaveRestoreGcodeState)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G91", "G1 X5", "SAVE_GCODE_STATE NAME=s1"});
    f.run({"G90", "G1 X100", "M83"});
    f.run({"RESTORE_GCODE_STATE NAME=s1 MOVE=1 MOVE_SPEED=50"});
    // Saved under G91 (relative) with absolute extrusion (M82 default)
    EXPECT_FALSE(f.gm_->absoluteCoord());
    EXPECT_TRUE(f.gm_->allowAbsoluteExtrude());
    // XYZ restored to saved last_position, E diff applied to base
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 5.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[1], 0.);
}

TEST(GcodeMove, RestoreUnknownStateErrors)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.out.clear();
    f.run("RESTORE_GCODE_STATE NAME=bogus");
    EXPECT_NE(f.out.find("Unknown g-code state"), std::string::npos);
}

// ---------------------------------------------------------------------------
// M114 / GET_POSITION
// ---------------------------------------------------------------------------

TEST(GcodeMove, M114ReportsPosition)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G1 X1.5 Y2.25 Z3", "G92 X0 Y0 Z0"});
    f.out.clear();
    f.run("M114");
    EXPECT_NE(f.out.find("X:0.000"), std::string::npos);
    EXPECT_NE(f.out.find("Y:0.000"), std::string::npos);
    EXPECT_NE(f.out.find("Z:0.000"), std::string::npos);
    EXPECT_NE(f.out.find("E:"), std::string::npos);
}

TEST(GcodeMove, GetPositionReportsAllSections)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("G1 X4");
    f.out.clear();
    f.run("GET_POSITION");
    EXPECT_NE(f.out.find("mcu:"), std::string::npos);
    EXPECT_NE(f.out.find("stepper:"), std::string::npos);
    EXPECT_NE(f.out.find("kinematic:"), std::string::npos);
    EXPECT_NE(f.out.find("toolhead:"), std::string::npos);
    EXPECT_NE(f.out.find("gcode:"), std::string::npos);
    EXPECT_NE(f.out.find("gcode base:"), std::string::npos);
    EXPECT_NE(f.out.find("gcode homing:"), std::string::npos);
    // kinematic position reflects the cartesian stepper coords
    EXPECT_NE(f.out.find("X:4.000000"), std::string::npos);
}

// ---------------------------------------------------------------------------
// Move transform
// ---------------------------------------------------------------------------

namespace {

class RecordingTransform : public MoveTransform {
public:
    void move(const Coord& newPos, double speed) override
    {
        calls.push_back({newPos, speed});
        pos_ = newPos;
    }
    Coord getPosition() const override { return pos_; }
    std::vector<std::pair<Coord, double>> calls;

private:
    Coord pos_ = Coord(4, 0.);
};

} // namespace

TEST(GcodeMove, SetMoveTransformInterceptsMoves)
{
    GmFixture f(cartesianConfig());
    f.ready();
    auto transform = std::make_shared<RecordingTransform>();
    auto* old = f.gm_->setMoveTransform(transform.get());
    // Upstream returns the toolhead when no transform was installed.
    EXPECT_EQ(old, dynamic_cast<MoveTransform*>(f.toolhead_.get()));
    f.out.clear();
    f.run("G1 X12 Y3 F3000");
    ASSERT_EQ(transform->calls.size(), 1u);
    EXPECT_DOUBLE_EQ(transform->calls[0].first[0], 12.);
    EXPECT_DOUBLE_EQ(transform->calls[0].first[1], 3.);
    EXPECT_DOUBLE_EQ(transform->calls[0].second, 50.);
    // last_position still tracks commanded coords
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[0], 12.);
}

TEST(GcodeMove, SetMoveTransformRejectsSecond)
{
    GmFixture f(cartesianConfig());
    f.ready();
    auto t1 = std::make_shared<RecordingTransform>();
    auto t2 = std::make_shared<RecordingTransform>();
    f.gm_->setMoveTransform(t1.get());
    EXPECT_THROW(f.gm_->setMoveTransform(t2.get()), ConfigError);
    // force=True replaces
    EXPECT_EQ(f.gm_->setMoveTransform(t2.get(), true), t1.get());
}

// ---------------------------------------------------------------------------
// Event handlers
// ---------------------------------------------------------------------------

TEST(GcodeMove, HomeRailsEndSnapsBaseToHoming)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("SET_GCODE_OFFSET X=10 Y=20 Z=30");
    // Simulate homing completing on all three axes: args[0] carries the
    // homed axis indices (KLIPPY-035 contract).
    StatusList axes;
    axes.items.push_back(statusInt(0));
    axes.items.push_back(statusInt(1));
    axes.items.push_back(statusInt(2));
    EventArgs args;
    args.push_back(statusArray(std::move(axes)));
    f.printer->sendEvent("homing:home_rails_end", args);
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[0], 10.);
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[1], 20.);
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[2], 30.);
}

TEST(GcodeMove, ActivateExtruderResetsEBase)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("G1 E50");
    // Simulate extruder re-activation (upstream sends
    // extruder:activate_extruder -> base_position[3] = last_position[3])
    auto ext = f.printer->lookupObject("extruder", nullptr);
    ASSERT_NE(ext, nullptr);
    f.printer->sendEvent("extruder:activate_extruder");
    EXPECT_DOUBLE_EQ(f.gm_->basePosition()[3],
                     f.gm_->lastPosition()[3]);
    EXPECT_DOUBLE_EQ(f.gm_->extrudeFactor(), 1.);
}

TEST(GcodeMove, ManualMoveResetsLastPosition)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run("G1 X10");
    // Force the toolhead somewhere else; toolhead:manual_move makes
    // gcode_move re-sync last_position from the transform.
    f.toolhead_->setPosition(Coord{40., 0., 0., 0.}, "");
    f.out.clear();
    f.toolhead_->manualMove({std::nullopt, 55., std::nullopt,
                             std::nullopt},
                            50.);
    EXPECT_DOUBLE_EQ(f.gm_->lastPosition()[1], 55.);
}

TEST(GcodeMove, UpdateExtraAxesRebuildsMap)
{
    GmFixture f(cartesianConfig());
    f.ready();
    // The dummy/real extruders both report 'E' — a duplicate id is
    // skipped and X/Y/Z/E remain the only mapped axes.
    auto st = f.gm_->getStatus(0.);
    const StatusMap* axisMap = nullptr;
    const auto* om =
        std::get_if<std::unique_ptr<StatusMap>>(
            &st.items.at("axis_map").data);
    ASSERT_NE(om, nullptr);
    axisMap = om->get();
    ASSERT_NE(axisMap, nullptr);
    EXPECT_EQ(axisMap->items.count("X"), 1u);
    EXPECT_EQ(axisMap->items.count("Y"), 1u);
    EXPECT_EQ(axisMap->items.count("Z"), 1u);
    EXPECT_EQ(axisMap->items.count("E"), 1u);
    EXPECT_EQ(axisMap->items.size(), 4u);
}

TEST(GcodeMove, StatusFields)
{
    GmFixture f(cartesianConfig());
    f.ready();
    f.run({"G91", "M220 S120", "G1 X2"});
    auto st = f.gm_->getStatus(0.);
    EXPECT_EQ(*statusBoolVal(st, "absolute_coordinates"), false);
    EXPECT_EQ(*statusBoolVal(st, "absolute_extrude"), true);
    EXPECT_DOUBLE_EQ(*statusNum(st, "extrude_factor"), 1.);
    EXPECT_DOUBLE_EQ(*statusNum(st, "speed_factor"), 1.2);
    const StatusList* pos = statusListVal(st, "position");
    ASSERT_NE(pos, nullptr);
    EXPECT_DOUBLE_EQ(listAt(*pos, 0), 2.);
    const StatusList* homing = statusListVal(st, "homing_origin");
    ASSERT_NE(homing, nullptr);
    EXPECT_DOUBLE_EQ(listAt(*homing, 0), 0.);
}


// ---------------------------------------------------------------------------
// KLIPPY-047 — gcode_arcs.py port: G2/G3 segmentation + plane handling.
// ---------------------------------------------------------------------------

namespace {

/// Load the [gcode_arcs] module (requires the section in the config).
std::shared_ptr<GCodeArcs> loadArcs(GmFixture& f)
{
    auto root = f.rootSection();
    auto obj = f.printer->loadObject(root, "gcode_arcs");
    auto arcs = std::dynamic_pointer_cast<GCodeArcs>(obj);
    EXPECT_NE(arcs, nullptr);
    return arcs;
}

std::string arcsConfig(const std::string& extra = "")
{
    return cartesianConfig() + "\n[gcode_arcs]\nresolution = 0.5\n" +
           extra;
}

} // namespace

TEST(GcodeArcs, QuadrantArcReachesTarget)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run({"G1 X10 Y0 F6000"});
    // Center = current + (I,J) = (20,0); start vector (-10,0), target
    // vector (0,10) -> 90 degree clockwise arc ending at (20,10).
    f.run("G2 X20 Y10 I10 J0");
    EXPECT_NEAR(f.gm_->lastPosition()[0], 20., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[1], 10., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[2], 0., 1e-9);
}

TEST(GcodeArcs, CounterclockwiseArcReachesTarget)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run({"G1 X10 Y20 F6000"});
    // Center = current + (I,J) = (20,20); 90 degree CCW arc through
    // (12.9,12.9) ending at (20,10) — inside position_min bounds.
    f.run("G3 X20 Y10 I10 J0");
    EXPECT_NEAR(f.gm_->lastPosition()[0], 20., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[1], 10., 1e-9);
}

TEST(GcodeArcs, FullCircleReturnsToStart)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run({"G1 X10 Y0 F6000"});
    // Target == current position with nonzero offset -> full circle
    // of radius 10 around center (10,10), staying in bounds.
    f.run("G2 X10 Y0 I0 J10");
    EXPECT_NEAR(f.gm_->lastPosition()[0], 10., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[1], 0., 1e-9);
}

TEST(GcodeArcs, HelicalArcMovesZ)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run({"G1 X10 Y0 F6000"});
    f.run("G2 X20 Y10 I10 J0 Z5");
    EXPECT_NEAR(f.gm_->lastPosition()[0], 20., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[1], 10., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[2], 5., 1e-9);
}

TEST(GcodeArcs, XZPlaneUsesIK)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run({"G1 X10 Z0 F6000"});
    f.run({"G18", "G2 X20 Z10 I10 K0"});
    EXPECT_NEAR(f.gm_->lastPosition()[0], 20., 1e-9);
    EXPECT_NEAR(f.gm_->lastPosition()[2], 10., 1e-9);
}

TEST(GcodeArcs, RelativeModeRejected)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run("G91");
    f.run("G2 X20 Y10 I10 J0");
    EXPECT_NE(f.out.find("does not support relative move mode"),
              std::string::npos);
}

TEST(GcodeArcs, MissingOffsetsRejected)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run("G2 X20 Y10");
    EXPECT_NE(f.out.find("requires IJ"), std::string::npos);
}

TEST(GcodeArcs, RParamRejected)
{
    GmFixture f(arcsConfig());
    ASSERT_NE(loadArcs(f), nullptr);
    f.ready();
    f.run("G2 X20 Y10 R15");
    EXPECT_NE(f.out.find("does not support R moves"), std::string::npos);
}

// ---------------------------------------------------------------------------
// KLIPPY-046 — firmware_retraction.py port: G10/G11 + parameter commands.
// ---------------------------------------------------------------------------

TEST(FirmwareRetraction, G10G11RetractCycle)
{
    GmFixture f(cartesianConfig() +
               "\n[firmware_retraction]\n"
               "retract_length = 5\n"
               "retract_speed = 30\n"
               "unretract_extra_length = 1\n"
               "unretract_speed = 15\n");
    auto root = f.rootSection();
    auto fr = f.printer->loadObject(root, "firmware_retraction");
    ASSERT_NE(fr, nullptr);
    f.ready();

    // G10: relative E-5 (retract_length), is_retracted latches.
    f.run("G10");
    EXPECT_NEAR(f.gm_->lastPosition()[3], -5., 1e-9);
    // Second G10 is a no-op while retracted.
    f.run("G10");
    EXPECT_NEAR(f.gm_->lastPosition()[3], -5., 1e-9);
    // G11: relative E+6 (retract + unretract_extra_length).
    f.run("G11");
    EXPECT_NEAR(f.gm_->lastPosition()[3], 1., 1e-9);
    // G11 again is a no-op.
    f.run("G11");
    EXPECT_NEAR(f.gm_->lastPosition()[3], 1., 1e-9);
}

TEST(FirmwareRetraction, SetAndGetRetraction)
{
    GmFixture f(cartesianConfig() +
               "\n[firmware_retraction]\n"
               "retract_length = 5\n"
               "retract_speed = 30\n");
    auto root = f.rootSection();
    ASSERT_NE(f.printer->loadObject(root, "firmware_retraction"), nullptr);
    f.ready();

    f.out.clear();
    f.run("GET_RETRACTION");
    EXPECT_NE(f.out.find("RETRACT_LENGTH=5.00000"), std::string::npos);
    EXPECT_NE(f.out.find("RETRACT_SPEED=30.00000"), std::string::npos);
    EXPECT_NE(f.out.find("UNRETRACT_EXTRA_LENGTH=0.00000"),
              std::string::npos);
    EXPECT_NE(f.out.find("UNRETRACT_SPEED=10.00000"),
              std::string::npos);

    f.run({"SET_RETRACTION RETRACT_LENGTH=8 UNRETRACT_EXTRA_LENGTH=2 "
           "RETRACT_SPEED=40 UNRETRACT_SPEED=20"});
    f.out.clear();
    f.run("GET_RETRACTION");
    EXPECT_NE(f.out.find("RETRACT_LENGTH=8.00000"), std::string::npos);
    EXPECT_NE(f.out.find("RETRACT_SPEED=40.00000"), std::string::npos);
    EXPECT_NE(f.out.find("UNRETRACT_EXTRA_LENGTH=2.00000"),
              std::string::npos);
    EXPECT_NE(f.out.find("UNRETRACT_SPEED=20.00000"),
              std::string::npos);
}

TEST(FirmwareRetraction, SetRetractionClearsRetractedState)
{
    GmFixture f(cartesianConfig() +
               "\n[firmware_retraction]\nretract_length = 5\n");
    auto root = f.rootSection();
    ASSERT_NE(f.printer->loadObject(root, "firmware_retraction"), nullptr);
    f.ready();

    f.run("G10");
    EXPECT_NEAR(f.gm_->lastPosition()[3], -5., 1e-9);
    // SET_RETRACTION resets is_retracted -> next G10 retracts again.
    f.run("SET_RETRACTION RETRACT_LENGTH=2");
    f.run("G10");
    EXPECT_NEAR(f.gm_->lastPosition()[3], -7., 1e-9);
}

TEST(FirmwareRetraction, StatusKeys)
{
    GmFixture f(cartesianConfig() +
               "\n[firmware_retraction]\n"
               "retract_length = 3.5\n"
               "retract_speed = 25\n"
               "unretract_extra_length = 0.5\n"
               "unretract_speed = 12\n");
    auto root = f.rootSection();
    auto fr = f.printer->loadObject(root, "firmware_retraction");
    ASSERT_NE(fr, nullptr);
    f.ready();

    auto st = fr->getStatus(0.);
    EXPECT_DOUBLE_EQ(*statusNum(st, "retract_length"), 3.5);
    EXPECT_DOUBLE_EQ(*statusNum(st, "retract_speed"), 25.);
    EXPECT_DOUBLE_EQ(*statusNum(st, "unretract_extra_length"), 0.5);
    EXPECT_DOUBLE_EQ(*statusNum(st, "unretract_speed"), 12.);
    // Upstream status does not expose unretract_length.
    EXPECT_EQ(st.items.count("unretract_length"), 0u);
}
