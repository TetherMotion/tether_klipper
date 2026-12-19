// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_master_ir_texec.cpp
 * @brief [ir_texec] module e2e: TMIR document on disk -> TEXEC command ->
 *        tagged trapq carriers -> stock itersolve/stepcompress steps.
 *
 *        The fixture wires a real Printer + cartesian toolhead + extruder
 *        (test_sensor) exactly like the other master suites, but keeps the
 *        MCU side unconnected: trapq contents and itersolve output are
 *        host-side, so no firmware emulation is needed.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "tether/export/MotionIR.hpp"
#include "tether/export/MotionIRCodec.hpp"
#include "tether/klipper/config/KlipperConfig.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/Extruder.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/HeaterModules.hpp"
#include "tether/klipper/host/Heaters.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/IrTexec.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/McuClockSync.hpp"
#include "tether/klipper/host/MotionSupport.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/Webhooks.hpp"
#include "tether/klipper/motion/IterSolve.hpp"
#include "tether/klipper/motion/StepCompress.hpp"
#include "tether/klipper/motion/TrapQ.hpp"
#include "tether/klipper/transport/LoopbackTransport.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;
using namespace tether::klipper::motion;
using GCodeExport::IrBlock;
using GCodeExport::IrChannelKind;
using GCodeExport::IrChannelStream;
using GCodeExport::IrDocument;
using GCodeExport::IrKnot;

namespace {

constexpr double kFreq = 1.0e6;
/// Arbitrary message ids for the drained step queue (same convention as
/// test_klipper_ir_motion.cpp).
constexpr uint32_t kQueueStepMsgid = 100;
constexpr uint32_t kSetDirMsgid = 101;
/// rotation_distance=40, microsteps=16, full_steps=200 -> 40/3200 mm/step.
constexpr double kCartesianStepMm = 0.0125;
/// rotation_distance=4 -> 4/3200 mm/step.
constexpr double kExtruderStepMm = 0.00125;

std::string stepperSection(char axis, int pinBase)
{
    return std::string("[stepper_") + axis + "]\n" +
           "step_pin = mcu:PC" + std::to_string(pinBase) + "\n" +
           "dir_pin = mcu:PC" + std::to_string(pinBase + 1) + "\n" +
           "rotation_distance = 40\n" +
           "microsteps = 16\n" +
           "full_steps_per_rotation = 200\n" +
           "endstop_pin = mcu:PC" + std::to_string(pinBase + 8) + "\n" +
           "position_min = -50\n" +
           "position_max = 50\n" +
           "position_endstop = 0\n" +
           "homing_positive_dir = false\n";
}

std::string testConfig(const std::string& tmirPath)
{
    return std::string(
               "[mcu]\nserial = /tmp/klipper_ir_texec_test\n\n"
               "[printer]\n"
               "kinematics = cartesian\n"
               "max_velocity = 100\n"
               "max_accel = 1000\n"
               "max_z_velocity = 10\n"
               "max_z_accel = 100\n\n"
               "[ir_texec]\n"
               "file = " + tmirPath + "\n\n") +
           stepperSection('x', 0) + stepperSection('y', 2) +
           stepperSection('z', 4) +
           std::string(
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

/// Minimal temperature sensor for the [extruder] section.
class FakeSensor : public TemperatureSensor {
public:
    void setupMinMax(double, double) override {}
    void setupCallback(std::function<void(double, double)>) override {}
    double getReportTimeDelta() const override { return 0.1; }
    std::pair<double, double> getTemp(double) override { return {0., 0.}; }
};

/// Two-block document, all channels linear (Hermite-exact):
///   block 0 (id 0, 1 s): X 0->10 mm, E 0->5 mm
///   block 1 (id 1, 1 s): X 10->20 mm, E 5->10 mm
IrDocument makeDoc()
{
    IrDocument doc;
    doc.channels = {
        {"X", IrChannelKind::Cartesian},
        {"Y", IrChannelKind::Cartesian},
        {"Z", IrChannelKind::Cartesian},
        {"E0_raw", IrChannelKind::Extruder},
    };
    auto linear = [](double p0, double p1, double t1) {
        const double v = (p1 - p0) / t1;
        return std::vector<IrKnot>{{0., p0, v}, {t1, p1, v}};
    };
    for (uint32_t id = 0; id < 2; ++id) {
        IrBlock b;
        b.id = id;
        b.duration = 1.0;
        const double x0 = 10. * id, e0 = 5. * id;
        b.streams.push_back({0, linear(x0, x0 + 10., 1.)});
        b.streams.push_back({3, linear(e0, e0 + 5., 1.)});
        doc.blocks.push_back(std::move(b));
    }
    return doc;
}

/// Deterministic clock sync (print time == monotonic offset).
class FakeSync : public McuClockSync {
public:
    explicit FakeSync(Reactor& reactor) : McuClockSync(reactor) {}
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
        return static_cast<int64_t>(eventtime * kFreq);
    }
    double estimateClockSystime(int64_t reqclock) const override
    {
        return static_cast<double>(reqclock) / kFreq;
    }
    double estimatedPrintTime(double) const override { return 0.; }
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

struct TexecFixture {
    explicit TexecFixture(const std::string& tmirPath)
    {
        printer = std::make_unique<Printer>(reactor, args);
        printer->addObject("pins", std::make_shared<PrinterPins>());
        printer->addObject("gcode",
                           std::make_shared<GcodeDispatch>(*printer));
        addEarlyPrinterObjectsWebhooks(*printer);
        registerMotionSupportModules(printer->moduleRegistry());
        registerGcodeMoveModule(printer->moduleRegistry());
        registerHomingModule(printer->moduleRegistry());
        registerHeaterModules(printer->moduleRegistry());
        registerIrTexecModule(printer->moduleRegistry());

        // MCU object + data dictionary (same minimal wiring as the
        // stepper-motion fixture; the loopback peer stays unconnected).
        config::KlipperConfig kcfg;
        config::withStandardCommands(kcfg, 180000000);
        kcfg.addResponse("shutdown static_string_id=%s clock=%u")
           .addResponse("is_shutdown static_string_id=%s clock=%u")
           .addResponse("starting");
        dict_ = kcfg.build();

        fileconfig_ =
            ConfigFileReader::buildFileconfig(testConfig(tmirPath),
                                              "test.cfg");
        tracking_ = std::make_shared<ConfigAccessTracking>();

        ConfigWrapper mcuCfg(printer.get(), &fileconfig_, tracking_,
                             "mcu");
        transport_ =
            std::make_shared<transport::LoopbackTransport>();
        sync_ = std::make_shared<FakeSync>(reactor);
        mcu_ = std::make_shared<Mcu>(mcuCfg, sync_, transport_);
        printer->addObject("mcu", mcu_);
        mcu_->serial().dict() = dict_;

        ConfigWrapper thCfg = section("printer");
        auto th = std::make_shared<ToolHead>(thCfg);
        printer->addObject("toolhead", th);
        toolhead_ = th;

        ConfigWrapper rootCfg = rootSection();
        if (printer->moduleRegistry().hasModule("gcode_move"))
            printer->loadObject(rootCfg, "gcode_move");

        // Heaters + fake sensor, then the [extruder] section.
        auto pheaters = std::dynamic_pointer_cast<PrinterHeaters>(
            printer->loadObject(rootCfg, "heaters"));
        pheaters->addSensorFactory(
            "test_sensor",
            [](ConfigWrapper&) {
                return std::make_shared<FakeSensor>();
            });
        addPrinterObjectsExtruder(rootCfg);

        // The module under test.
        printer->loadObject(rootCfg, "ir_texec");

        gcode_ = dynamic_cast<GcodeDispatch*>(
            printer->lookupObject("gcode").get());
        gcode_->registerOutputHandler(
            [this](const std::string& msg) { out.push_back(msg); });
        printer->sendEvent("klippy:ready");
    }

    ConfigWrapper rootSection()
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             "printer");
    }

    ConfigWrapper section(const std::string& name)
    {
        return ConfigWrapper(printer.get(), &fileconfig_, tracking_,
                             name);
    }

    /// Tagged (irBlock != nullptr) moves on a trapq.
    static std::vector<const TrapqMove*> irMoves(const TrapQ& tq)
    {
        std::vector<const TrapqMove*> res;
        for (const auto& m : tq.moves())
            if (m.irBlock)
                res.push_back(&m);
        return res;
    }

    StepperKinematics* xKinematics()
    {
        auto* kin = toolhead_->getKinematics();
        for (MCUStepper* s : kin->getSteppers()) {
            auto* sk = s->getStepperKinematics();
            if (sk && sk->cartProj[0] != 0.)
                return sk;
        }
        return nullptr;
    }

    StepperKinematics* eKinematics()
    {
        auto extObj = printer->lookupObject("extruder", nullptr);
        auto* ext = dynamic_cast<PrinterExtruder*>(extObj.get());
        if (!ext || !ext->extruderStepper() || !ext->extruderStepper()->stepper())
            return nullptr;
        return ext->extruderStepper()->stepper()->getStepperKinematics();
    }

    /// Generate all queued steps up to flushTime on one stepper.
    static void generate(StepperKinematics& sk, StepCompress& sc,
                         TrapQ& tq, double stepDist, double flushTime)
    {
        itersolveSetTrapq(sk, &tq, stepDist);
        itersolveGenerateSteps(sk, sc, flushTime);
        sc.flush(UINT64_MAX);
    }

    Reactor reactor;
    StartArgs args;
    std::unique_ptr<Printer> printer;
    ConfigFile fileconfig_;
    ConfigAccessTrackingPtr tracking_;
    std::shared_ptr<FakeSync> sync_;
    std::shared_ptr<Mcu> mcu_;
    std::shared_ptr<transport::LoopbackTransport> transport_;
    protocol::DataDictionary dict_;
    std::shared_ptr<ToolHead> toolhead_;
    GcodeDispatch* gcode_ = nullptr;
    std::vector<std::string> out;
};

std::string writeTmir(const IrDocument& doc, const char* name)
{
    const std::string path = std::string("/tmp/") + name;
    const auto bytes = GCodeExport::irEncodeBinary(doc);
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(bytes.data()),
              static_cast<std::streamsize>(bytes.size()));
    return path;
}

} // namespace

TEST(IrTexecModule, TexecSchedulesTaggedCarriers) {
    const auto path = writeTmir(makeDoc(), "klipper_ir_texec_a.tmir");
    TexecFixture f(path);

    ASSERT_TRUE(f.gcode_);
    f.gcode_->processCommands({"TEXEC ID=0"}, false);
    ASSERT_FALSE(f.out.empty());
    EXPECT_NE(f.out.back().find("TEXEC 0 scheduled"), std::string::npos);

    // Toolhead trapq: exactly one tagged carrier spanning the block.
    TrapQ* tq = f.toolhead_->getTrapq();
    const auto carriers = TexecFixture::irMoves(*tq);
    ASSERT_EQ(carriers.size(), 1u);
    EXPECT_DOUBLE_EQ(carriers[0]->moveT, 1.0);

    // Extruder trapq: one tagged carrier as well.
    auto extObj = f.printer->lookupObject("extruder", nullptr);
    auto* ext = dynamic_cast<PrinterExtruder*>(extObj.get());
    ASSERT_NE(ext, nullptr);
    const auto ecarriers = TexecFixture::irMoves(*ext->getTrapq());
    ASSERT_EQ(ecarriers.size(), 1u);

    // Steppers are attached (dispatch context installed).
    StepperKinematics* skX = f.xKinematics();
    StepperKinematics* skE = f.eKinematics();
    ASSERT_NE(skX, nullptr);
    ASSERT_NE(skE, nullptr);
    EXPECT_NE(skX->userData, nullptr);
    EXPECT_NE(skE->userData, nullptr);
}

TEST(IrTexecModule, StepsTrackIRThroughModule) {
    const auto path = writeTmir(makeDoc(), "klipper_ir_texec_b.tmir");
    TexecFixture f(path);

    // Schedule both blocks back to back.
    f.gcode_->processCommands({"TEXEC ID=0"}, false);
    f.gcode_->processCommands({"TEXEC ID=1"}, false);

    TrapQ* tq = f.toolhead_->getTrapq();
    ASSERT_EQ(TexecFixture::irMoves(*tq).size(), 2u);

    StepperKinematics* skX = f.xKinematics();
    StepperKinematics* skE = f.eKinematics();
    ASSERT_NE(skX, nullptr);
    ASSERT_NE(skE, nullptr);

    // Flush window: end of the last carrier.
    double flushTime = 0.;
    for (const auto& m : tq->moves())
        if (m.irBlock)
            flushTime = std::max(flushTime, m.printTime + m.moveT);
    ASSERT_GT(flushTime, 0.);

    std::deque<QueuedStepMessage> mq;
    StepCompress scX{&mq}, scE{&mq};
    for (auto* sc : {&scX, &scE}) {
        sc->fill(7, 50, kQueueStepMsgid, kSetDirMsgid);
        sc->setTime(0., kFreq);
    }

    // Toolhead trapq feeds X; extruder trapq feeds E.
    auto* ext = dynamic_cast<PrinterExtruder*>(
        f.printer->lookupObject("extruder", nullptr).get());
    ASSERT_NE(ext, nullptr);
    TexecFixture::generate(*skX, scX, *tq, kCartesianStepMm,
                           flushTime + 0.01);
    TexecFixture::generate(*skE, scE, *ext->getTrapq(), kExtruderStepMm,
                           flushTime + 0.01);

    // X ends at IR X=20 (offset 0: empty queue -> toolhead pos 0,0,0).
    EXPECT_NEAR(itersolveGetCommandedPos(*skX), 20., 0.05)
        << "final X " << itersolveGetCommandedPos(*skX);
    // E ends at IR E=10 in relative mode (0 + 5 + 5).
    EXPECT_NEAR(itersolveGetCommandedPos(*skE), 10., 0.02)
        << "final E " << itersolveGetCommandedPos(*skE);
}

TEST(IrTexecModule, UnknownBlockAndMissingFile) {
    const auto path = writeTmir(makeDoc(), "klipper_ir_texec_c.tmir");
    TexecFixture f(path);
    EXPECT_THROW(f.gcode_->processCommands({"TEXEC ID=99"}, false),
                 CommandError);

    // A second fixture whose [ir_texec] file does not exist must fail
    // TEXEC with a descriptive CommandError.
    Printer printer2(f.reactor, f.args);
    printer2.addObject("pins", std::make_shared<PrinterPins>());
    printer2.addObject("gcode",
                       std::make_shared<GcodeDispatch>(printer2));
    addEarlyPrinterObjectsWebhooks(printer2);
    registerMotionSupportModules(printer2.moduleRegistry());
    registerGcodeMoveModule(printer2.moduleRegistry());
    registerHomingModule(printer2.moduleRegistry());
    registerHeaterModules(printer2.moduleRegistry());
    registerIrTexecModule(printer2.moduleRegistry());

    auto fc2 = ConfigFileReader::buildFileconfig(
        testConfig("/tmp/klipper_ir_texec_missing.tmir"), "test2.cfg");
    auto tracking2 = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper root2(&printer2, &fc2, tracking2, "printer");
    printer2.loadObject(root2, "ir_texec");

    auto* g2 = dynamic_cast<GcodeDispatch*>(
        printer2.lookupObject("gcode").get());
    ASSERT_NE(g2, nullptr);
    g2->registerOutputHandler([](const std::string&) {});
    printer2.sendEvent("klippy:ready");
    EXPECT_THROW(g2->processCommands({"TEXEC ID=0"}, false), CommandError);
}
