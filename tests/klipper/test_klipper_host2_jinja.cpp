/**
 * @file test_klipper_host2_jinja.cpp
 * @brief Conformance tests for the host2 Jinja2 template engine.
 *
 * Covers the dependency-level Jinja2Cpp surface required by KLIPPY-002 and
 * the lazy `printer` status binding used by Klipper macros.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/TemplateEngine.hpp"

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace tether::klipper::host {
namespace {

StatusValue cloneStatus(const StatusValue& value) {
    const auto& data = value.data;
    if (const auto* v = std::get_if<bool>(&data)) return statusBool(*v);
    if (const auto* v = std::get_if<int64_t>(&data)) return statusInt(*v);
    if (const auto* v = std::get_if<double>(&data)) return statusDouble(*v);
    if (const auto* v = std::get_if<std::string>(&data)) return statusString(*v);
    if (const auto* v = std::get_if<std::unique_ptr<StatusList>>(&data)) {
        StatusList out;
        out.items.reserve((*v)->items.size());
        for (const auto& item : (*v)->items) out.items.push_back(cloneStatus(item));
        return statusArray(std::move(out));
    }
    if (const auto* v = std::get_if<std::unique_ptr<StatusMap>>(&data)) {
        StatusMap out;
        for (const auto& [key, item] : (*v)->items) out.items[key] = cloneStatus(item);
        return statusObject(std::move(out));
    }
    return statusNull();
}

class FakeStatusObject : public IStatusObject {
public:
    explicit FakeStatusObject(StatusMap status) : status_(std::move(status)) {}

    bool hasGetStatus() const override { return true; }

    StatusMap getStatus(double /*eventtime*/) override {
        ++calls_;
        StatusMap out;
        for (const auto& [key, value] : status_.items) {
            out.items[key] = cloneStatus(value);
        }
        return out;
    }

    int calls() const { return calls_; }

private:
    StatusMap status_;
    int calls_ = 0;
};

class DummyPauseGuard : public IStatusPauseGuard {};

class FakePrinterStatusSource : public IPrinterStatusSource {
public:
    void addObject(std::string name, StatusMap status) {
        names_.push_back(name);
        objects_.emplace(name, std::make_unique<FakeStatusObject>(std::move(status)));
    }

    std::vector<std::string> statusObjectNames() const override { return names_; }

    IStatusObject* findStatusObject(std::string_view name) override {
        const auto it = objects_.find(std::string(name));
        return it == objects_.end() ? nullptr : it->second.get();
    }

    double monotonicTime() override { return 123.456; }

    std::unique_ptr<IStatusPauseGuard> assertNoPause() override {
        return std::make_unique<DummyPauseGuard>();
    }

    FakeStatusObject* object(const std::string& name) {
        return static_cast<FakeStatusObject*>(findStatusObject(name));
    }

private:
    std::vector<std::string> names_;
    std::map<std::string, std::unique_ptr<FakeStatusObject>> objects_;
};

StatusMap makeToolheadStatus() {
    StatusMap out;
    StatusList position;
    position.items.reserve(3);
    position.items.push_back(statusInt(10));
    position.items.push_back(statusInt(20));
    position.items.push_back(statusInt(30));
    out.items["position"] = statusArray(std::move(position));
    out.items["temperature"] = statusDouble(55.5);
    return out;
}

StatusMap makeMacroStatus() {
    StatusMap out;
    out.items["enabled"] = statusBool(true);
    out.items["my_var"] = statusString("macro-ok");
    return out;
}

TemplateRenderInput renderInput() {
    TemplateRenderInput input;
    input.rawparams = "X1 Y2";
    return input;
}

TEST(TemplateEngineTest, HelloWorldAndVariables) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("hello", "Hello {{ name }}!").has_value());

    auto input = renderInput();
    input.variables["name"] = statusString("world");

    auto rendered = engine.render("hello", input);
    ASSERT_TRUE(rendered.has_value()) << (rendered.has_value() ? "" : rendered.error().message());
    EXPECT_EQ(*rendered, "Hello world!");
}

TEST(TemplateEngineTest, ControlFlowForAndLoop) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("flow",
        "{% for x in items %}{{ loop.index }}:{{ x }};{% endfor %}").has_value());

    StatusList items;
    items.items.reserve(2);
    items.items.push_back(statusInt(7));
    items.items.push_back(statusInt(8));

    auto input = renderInput();
    input.variables["items"] = statusArray(std::move(items));

    auto rendered = engine.render("flow", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "1:7;2:8;");
}

TEST(TemplateEngineTest, NestedLookupDictAndList) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("nested",
        "{{ cfg.limits.max }}/{{ cfg['limits']['max'] }}/{{ pos[1] }}").has_value());

    StatusMap limits;
    limits.items["max"] = statusInt(100);
    StatusMap cfg;
    cfg.items["speed"] = statusDouble(1.5);
    cfg.items["limits"] = statusObject(std::move(limits));

    StatusList pos;
    pos.items.reserve(3);
    pos.items.push_back(statusInt(1));
    pos.items.push_back(statusInt(2));
    pos.items.push_back(statusInt(3));

    auto input = renderInput();
    input.variables["cfg"] = statusObject(std::move(cfg));
    input.variables["pos"] = statusArray(std::move(pos));

    auto rendered = engine.render("nested", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "100/100/2");
}

TEST(TemplateEngineTest, SlicingFiltersAndOperators) {
    TemplateEngine engine;
    auto loadResult = engine.load("ops",
        "{{ pos[:2]|join(',') }}|{% if 'a' in names %}in{% else %}out{% endif %}|{{ missing is defined }}");
    ASSERT_TRUE(loadResult.has_value()) << (!loadResult ? loadResult.error().message() : "");

    StatusList pos;
    pos.items.reserve(3);
    pos.items.push_back(statusInt(10));
    pos.items.push_back(statusInt(20));
    pos.items.push_back(statusInt(30));
    StatusList names;
    names.items.reserve(2);
    names.items.push_back(statusString("x"));
    names.items.push_back(statusString("y"));

    auto input = renderInput();
    input.variables["pos"] = statusArray(std::move(pos));
    input.variables["names"] = statusArray(std::move(names));

    auto rendered = engine.render("ops", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "10,20|out|False");
}

TEST(TemplateEngineTest, SliceVariants) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("slices",
        "{{ pos[-2:]|join(',') }}|{{ pos[::2]|join(',') }}|{{ pos[::-1]|join(',') }}|"
        "{{ s[1:4] }}|{% for i in pos[1:3] %}{{ i }}{% endfor %}").has_value());

    StatusList pos;
    pos.items.reserve(4);
    pos.items.push_back(statusInt(1));
    pos.items.push_back(statusInt(2));
    pos.items.push_back(statusInt(3));
    pos.items.push_back(statusInt(4));

    auto input = renderInput();
    input.variables["pos"] = statusArray(std::move(pos));
    input.variables["s"] = statusString("abcdef");

    auto rendered = engine.render("slices", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "3,4|1,3|4,3,2,1|bcd|23");
}

TEST(TemplateEngineTest, WhitespaceControlAndDefaultFilter) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("ws", "a {{- 'b' -}} c {{ missing|default('d') }}").has_value());

    auto rendered = engine.render("ws", renderInput());
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "abc d");
}

TEST(TemplateEngineTest, LazyPrinterStatusBinding) {
    FakePrinterStatusSource source;
    source.addObject("toolhead", makeToolheadStatus());
    source.addObject("gcode_macro START_PRINT", makeMacroStatus());

    TemplateEngine engine;
    ASSERT_TRUE(engine.load("printer",
        "{{ printer.toolhead.position[0] }},{{ printer.toolhead.position[1] }}|"
        "{{ printer['gcode_macro START_PRINT'].my_var }}|"
        "{{ printer.toolhead.temperature }}").has_value());

    auto input = renderInput();
    input.printerStatus = &source;

    auto rendered = engine.render("printer", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "10,20|macro-ok|55.5");

    // Each printer object status is materialized once per render even when
    // referenced multiple times.
    EXPECT_EQ(source.object("toolhead")->calls(), 1);
    EXPECT_EQ(source.object("gcode_macro START_PRINT")->calls(), 1);
}

TEST(TemplateEngineTest, PrinterUnknownObjectIsUndefined) {
    FakePrinterStatusSource source;
    source.addObject("toolhead", makeToolheadStatus());

    TemplateEngine engine;
    ASSERT_TRUE(engine.load("missing", "{{ printer.no_such_object is defined }}").has_value());

    auto input = renderInput();
    input.printerStatus = &source;

    auto rendered = engine.render("missing", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "False");
}

TEST(TemplateEngineTest, ActionRespondInfo) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("act", "{{ action_respond_info('hello') }}done").has_value());

    std::vector<std::string> messages;
    auto input = renderInput();
    input.actions.respondInfo = [&messages](const std::string& msg) { messages.push_back(msg); };

    auto rendered = engine.render("act", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "done");
    ASSERT_EQ(messages.size(), 1u);
    EXPECT_EQ(messages[0], "hello");
}

TEST(TemplateEngineTest, ActionRaiseErrorFailsRender) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("raise", "{{ action_raise_error('boom') }}").has_value());

    auto rendered = engine.render("raise", renderInput());
    EXPECT_FALSE(rendered.has_value());
}

TEST(TemplateEngineTest, ActionCallRemoteMethodKwargs) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("remote",
        "{{ action_call_remote_method('print.start', filename='x.gcode', count=2) }}").has_value());

    std::string method;
    StatusMap kwargs;
    auto input = renderInput();
    input.actions.callRemoteMethod = [&](const std::string& m, StatusMap kw) {
        method = m;
        kwargs = std::move(kw);
    };

    auto rendered = engine.render("remote", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(method, "print.start");
    ASSERT_TRUE(kwargs.items.count("filename") == 1u);
    ASSERT_TRUE(kwargs.items.count("count") == 1u);
    EXPECT_EQ(kwargs.items.at("filename").data.index(), 4u); // std::string alternative
    EXPECT_EQ(kwargs.items.at("count").data.index(), 2u);    // int64_t alternative
}

TEST(TemplateEngineTest, ParamsAndRawparams) {
    TemplateEngine engine;
    ASSERT_TRUE(engine.load("params", "{{ params.speed }}|{{ rawparams }}").has_value());

    auto input = renderInput();
    input.params["speed"] = statusDouble(42.0);
    input.rawparams = "X1 Y2";

    auto rendered = engine.render("params", input);
    ASSERT_TRUE(rendered.has_value());
    EXPECT_EQ(*rendered, "42|X1 Y2");
}

} // namespace
} // namespace tether::klipper::host
