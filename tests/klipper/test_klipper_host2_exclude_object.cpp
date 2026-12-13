// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_host2_exclude_object.cpp
 * @brief KLIPPY-067 — host2 exclude_object parity: object definitions,
 *        exclusion/reset, current-object tracking, the status dict, and
 *        the move-transform wiring, driven over the loopback MCU
 *        fixture so gcode_move/toolhead are the real objects.
 */

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <variant>
#include <string>
#include <vector>

#include "host2_mcu_fixture.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ExcludeObject.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"

using namespace tether::klipper;
using namespace tether::klipper::host;

namespace {

std::string config()
{
    return "[mcu]\nserial = /tmp/klipper_homing_test\n\n"
           "[toolhead]\n"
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
    Fixture() : f(config())
    {
        registerExcludeObjectModule(f.printer->moduleRegistry());
        toolhead = f.makeToolHead({});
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

TEST(ExcludeObjectHost2, DefineExposeObjectsInStatus)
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

TEST(ExcludeObjectHost2, ExcludeAndResetObjects)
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

TEST(ExcludeObjectHost2, CurrentObjectTracksStartAndEnd)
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

TEST(ExcludeObjectHost2, CurrentWithoutObjectIsCommandError)
{
    Fixture fx;
    EXPECT_THROW(fx.send("EXCLUDE_OBJECT CURRENT=1"), CommandError);
}

TEST(ExcludeObjectHost2, ResetFileClearsDefinitionsAndExclusions)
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

TEST(ExcludeObjectHost2, ListCommandsReportState)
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
