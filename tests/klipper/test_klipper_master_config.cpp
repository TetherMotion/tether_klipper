/**
 * @file test_klipper_master_config.cpp
 * @brief Tests for the master config parser (KLIPPY-006).
 *
 * Covers Python configparser semantics (sections, option case, DEFAULT
 * fallback, continuations, comments, delimiters, duplicate handling),
 * [include ...] resolution, autosave block handling, ConfigWrapper typed
 * access with use tracking, and unused-option validation.
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/Printer.hpp"

#include <filesystem>
#include <fstream>
#include <regex>
#include <string>

namespace tether::klipper::host {
namespace {

using tether::klipper::host::ConfigError;

ConfigFile parse(const std::string& data, const std::string& name = "test.cfg")
{
    return ConfigFileReader::buildFileconfig(data, name);
}

// -- ConfigFile: sections/options ------------------------------------------------

TEST(ConfigFile, SectionsAndOptionsAreOrdered)
{
    ConfigFile fc = parse("[b]\ny=2\nx=1\n[a]\nz=3\n");
    EXPECT_EQ(fc.sections(), (std::vector<std::string>{"b", "a"}));
    EXPECT_EQ(fc.options("b"), (std::vector<std::string>{"y", "x"}));
    EXPECT_EQ(fc.get("b", "x"), "1");
}

TEST(ConfigFile, OptionNamesAreLowercasedSectionNamesAreNot)
{
    ConfigFile fc = parse("[MySection]\nMyOpt = VaL\n");
    EXPECT_TRUE(fc.hasSection("MySection"));
    EXPECT_TRUE(fc.hasOption("MySection", "myopt"));
    EXPECT_EQ(fc.get("MySection", "MYOPT"), "VaL");
    EXPECT_EQ(fc.options("MySection"),
              (std::vector<std::string>{"myopt"}));
}

TEST(ConfigFile, SectionNameWhitespaceIsVerbatim)
{
    ConfigFile fc = parse("[  spaced  ]\nx=1\n");
    EXPECT_TRUE(fc.hasSection("  spaced  "));
}

TEST(ConfigFile, DefaultSectionSuppliesFallback)
{
    ConfigFile fc = parse("[DEFAULT]\ncommon = yes\n[a]\nx=1\n");
    EXPECT_TRUE(fc.hasOption("a", "common"));
    EXPECT_EQ(fc.get("a", "common"), "yes");
    EXPECT_FALSE(fc.hasSection("DEFAULT"));
    // Section-local option wins over DEFAULT.
    ConfigFile fc2 = parse("[DEFAULT]\nv=def\n[a]\nv=local\n");
    EXPECT_EQ(fc2.get("a", "v"), "local");
}

TEST(ConfigFile, BothEqualsAndColonDelimiters)
{
    ConfigFile fc = parse("[s]\na = 1\nb : 2\nc=3\n");
    EXPECT_EQ(fc.get("s", "a"), "1");
    EXPECT_EQ(fc.get("s", "b"), "2");
    EXPECT_EQ(fc.get("s", "c"), "3");
}

TEST(ConfigFile, FirstDelimiterWins)
{
    ConfigFile fc = parse("[s]\na=b=c\n");
    EXPECT_EQ(fc.get("s", "a"), "b=c");
}

TEST(ConfigFile, InlineCommentsHashAndSemicolon)
{
    ConfigFile fc = parse("[s]\na = 1 # comment\nb = 2 ; comment\n"
                          "c = 3#notcomment\nd = 4;notcomment\n"
                          "# full line comment\n; another\n");
    EXPECT_EQ(fc.get("s", "a"), "1");
    EXPECT_EQ(fc.get("s", "b"), "2");
    // '#' and ';' NOT preceded by whitespace are kept.
    EXPECT_EQ(fc.get("s", "c"), "3#notcomment");
    EXPECT_EQ(fc.get("s", "d"), "4;notcomment");
    EXPECT_EQ(fc.options("s").size(), 4u);
}

TEST(ConfigFile, ContinuationLinesJoinWithNewlines)
{
    ConfigFile fc = parse("[gcode_macro M]\ngcode:\n"
                          "    G1 X1\n"
                          "    G1 Y2\n"
                          "other = 5\n");
    // Upstream: ['' , 'G1 X1', 'G1 Y2'] joined -> leading newline preserved.
    EXPECT_EQ(fc.get("gcode_macro M", "gcode"), "\nG1 X1\nG1 Y2");
    EXPECT_EQ(fc.get("gcode_macro M", "other"), "5");
}

TEST(ConfigFile, EmptyLinesInsideValues)
{
    ConfigFile fc = parse("[s]\na = 1\n\n    continued\n\nb = 2\n");
    // 'a' value: '1' + '' (empty line) + 'continued' => "1\n\ncontinued"
    EXPECT_EQ(fc.get("s", "a"), "1\n\ncontinued");
    EXPECT_EQ(fc.get("s", "b"), "2");
}

TEST(ConfigFile, TrailingWhitespaceStrippedFromValues)
{
    ConfigFile fc = parse("[s]\na = hello   \n");
    EXPECT_EQ(fc.get("s", "a"), "hello");
}

TEST(ConfigFile, DuplicateSectionsMerge)
{
    ConfigFile fc = parse("[s]\na=1\n[t]\nb=2\n[s]\nc=3\n");
    EXPECT_EQ(fc.sections(), (std::vector<std::string>{"s", "t"}));
    EXPECT_EQ(fc.get("s", "a"), "1");
    EXPECT_EQ(fc.get("s", "c"), "3");
}

TEST(ConfigFile, DuplicateOptionLastWins)
{
    ConfigFile fc = parse("[s]\na=1\na=2\n");
    EXPECT_EQ(fc.get("s", "a"), "2");
    // Position kept from first definition (dict semantics).
    EXPECT_EQ(fc.options("s"), (std::vector<std::string>{"a"}));
}

TEST(ConfigFile, OptionBeforeSectionIsError)
{
    EXPECT_THROW(parse("a=1\n[s]\nb=2\n"), ConfigError);
}

TEST(ConfigFile, LineWithoutDelimiterIsError)
{
    EXPECT_THROW(parse("[s]\njust some text\n"), ConfigError);
}

TEST(ConfigFile, MissingOptionThrows)
{
    ConfigFile fc = parse("[s]\na=1\n");
    EXPECT_THROW(fc.get("s", "missing"), ConfigError);
    EXPECT_THROW(fc.get("nosuch", "a"), ConfigError);
}

TEST(ConfigFile, TypedGetters)
{
    ConfigFile fc = parse("[s]\ni = 42\nf = 1.5\nb1 = yes\nb2 = OFF\n"
                          "bad_i = xx\n");
    EXPECT_EQ(fc.getInt("s", "i"), 42);
    EXPECT_DOUBLE_EQ(fc.getFloat("s", "f"), 1.5);
    EXPECT_TRUE(fc.getBoolean("s", "b1"));
    EXPECT_FALSE(fc.getBoolean("s", "b2"));
    EXPECT_THROW(fc.getInt("s", "bad_i"), ConfigError);
    EXPECT_THROW(fc.getBoolean("s", "i"), ConfigError);
}

TEST(ConfigFile, PythonIntSyntax)
{
    ConfigFile fc = parse("[s]\na = 1_000\nb = -5\nc = +7\n");
    EXPECT_EQ(fc.getInt("s", "a"), 1000);
    EXPECT_EQ(fc.getInt("s", "b"), -5);
    EXPECT_EQ(fc.getInt("s", "c"), 7);
    EXPECT_THROW(ConfigFile::parseInt("1__0"), std::exception);
}

TEST(ConfigFile, SetAddRemoveSection)
{
    ConfigFile fc;
    fc.addSection("s");
    fc.set("s", "Opt", "v");
    EXPECT_EQ(fc.get("s", "opt"), "v");
    EXPECT_TRUE(fc.removeSection("s"));
    EXPECT_FALSE(fc.hasSection("s"));
    EXPECT_THROW(fc.addSection("DEFAULT"), ConfigError);
    fc.addSection("d");
    EXPECT_THROW(fc.addSection("d"), ConfigError);
    EXPECT_THROW(fc.set("missing", "x", "y"), ConfigError);
}

TEST(ConfigFile, WriteRoundTrip)
{
    ConfigFile fc = parse("[s]\na = 1\nb = line1\n\tline2\n");
    std::string out = fc.writeToString();
    ConfigFile fc2 = parse(out);
    EXPECT_EQ(fc2.get("s", "a"), "1");
    EXPECT_EQ(fc2.get("s", "b"), "line1\nline2");
}

// -- Includes ---------------------------------------------------------------------

class TempDir {
public:
    TempDir()
    {
        dir_ = std::filesystem::temp_directory_path() /
               ("tether_cfg_test_" + std::to_string(::getpid()) + "_" +
                std::to_string(counter_++));
        std::filesystem::create_directories(dir_);
    }
    ~TempDir() { std::filesystem::remove_all(dir_); }
    std::filesystem::path write(const std::string& name,
                                const std::string& data)
    {
        auto p = dir_ / name;
        std::filesystem::create_directories(p.parent_path());
        std::ofstream f(p);
        f << data;
        return p;
    }
    std::string str() const { return dir_.string(); }

private:
    static int counter_;
    std::filesystem::path dir_;
};
int TempDir::counter_ = 0;

TEST(ConfigFileReader, IncludeRelativeAndOverride)
{
    TempDir td;
    td.write("inc.cfg", "[s]\na=from_inc\nb=inc_only\n");
    auto main = td.write("main.cfg",
                         "[s]\na=main\n[include inc.cfg]\n");
    ConfigFile fc = ConfigFileReader::buildFileconfigWithIncludes(
        ConfigFileReader::readConfigFile(main.string()), main.string());
    // Later definition wins (strict=False).
    EXPECT_EQ(fc.get("s", "a"), "from_inc");
    EXPECT_EQ(fc.get("s", "b"), "inc_only");
}

TEST(ConfigFileReader, IncludeMissingFileIsError)
{
    TempDir td;
    auto main = td.write("main.cfg", "[s]\na=1\n[include nope.cfg]\n");
    EXPECT_THROW(
        ConfigFileReader::buildFileconfigWithIncludes(
            ConfigFileReader::readConfigFile(main.string()), main.string()),
        ConfigError);
}

TEST(ConfigFileReader, IncludeGlobSorted)
{
    TempDir td;
    td.write("inc/a.cfg", "[s]\nv=a\n");
    td.write("inc/b.cfg", "[s]\nv=b\n");
    auto main = td.write("main.cfg", "[include inc/*.cfg]\n");
    ConfigFile fc = ConfigFileReader::buildFileconfigWithIncludes(
        ConfigFileReader::readConfigFile(main.string()), main.string());
    // Sorted glob: a.cfg then b.cfg; last wins.
    EXPECT_EQ(fc.get("s", "v"), "b");
}

TEST(ConfigFileReader, DuplicateIncludeMergesLinearly)
{
    TempDir td;
    td.write("a.cfg", "[s]\nv=a\n");
    td.write("b.cfg", "[s]\nv=b\n");
    // Upstream buffers lines between includes so ordering stays linear:
    // a.cfg, then the buffered main lines, then b.cfg.
    auto main = td.write(
        "main.cfg",
        "[include a.cfg]\n[s]\nv=main\n[include b.cfg]\n");
    ConfigFile fc = ConfigFileReader::buildFileconfigWithIncludes(
        ConfigFileReader::readConfigFile(main.string()), main.string());
    EXPECT_EQ(fc.get("s", "v"), "b");

    // Including the same file twice is allowed upstream (visited is
    // per-resolution-path, not global) and merges idempotently.
    auto main2 = td.write(
        "main2.cfg",
        "[include a.cfg]\n[include a.cfg]\n");
    ConfigFile fc2 = ConfigFileReader::buildFileconfigWithIncludes(
        ConfigFileReader::readConfigFile(main2.string()), main2.string());
    EXPECT_EQ(fc2.get("s", "v"), "a");
}

TEST(ConfigFileReader, RecursiveIncludeIsError)
{
    TempDir td;
    td.write("self.cfg", "[include self.cfg]\n[s]\na=1\n");
    auto main = td.write("main.cfg", "[include self.cfg]\n");
    EXPECT_THROW(
        ConfigFileReader::buildFileconfigWithIncludes(
            ConfigFileReader::readConfigFile(main.string()), main.string()),
        ConfigError);
}

TEST(ConfigFileReader, CrLfNormalization)
{
    TempDir td;
    auto f = td.write("crlf.cfg", "[s]\r\na = 1\r\n");
    std::string data = ConfigFileReader::readConfigFile(f.string());
    EXPECT_EQ(data.find('\r'), std::string::npos);
    ConfigFile fc = ConfigFileReader::buildFileconfig(data, f.string());
    EXPECT_EQ(fc.get("s", "a"), "1");
}

// -- ConfigWrapper ------------------------------------------------------------------

struct WrapperFixture {
    WrapperFixture()
        : fc(ConfigFileReader::buildFileconfig(
              "[s]\nname = test\nnum = 10\nf = 2.5\nflag = yes\n"
              "mode = spi\nitems = a, b ,c\nnums = 1,2,3\n",
              "w.cfg")),
          tracking(std::make_shared<ConfigAccessTracking>()),
          w(nullptr, &fc, tracking, "s")
    {
    }
    ConfigFile fc;
    ConfigAccessTrackingPtr tracking;
    ConfigWrapper w;
};

TEST(ConfigWrapper, TypedAccess) {
    WrapperFixture f;
    EXPECT_EQ(f.w.get("name"), "test");
    EXPECT_EQ(f.w.getInt("num"), 10);
    EXPECT_DOUBLE_EQ(f.w.getFloat("f"), 2.5);
    EXPECT_TRUE(f.w.getBool("flag"));
}

TEST(ConfigWrapper, AccessTrackingRecordsTypedValues) {
    WrapperFixture f;
    f.w.getInt("num");
    f.w.getFloat("f");
    f.w.getBool("flag");
    f.w.get("name");
    ASSERT_EQ(f.tracking->size(), 4u);
    auto& t = *f.tracking;
    EXPECT_TRUE(std::holds_alternative<int64_t>(
        t[{"s", "num"}].data));
    EXPECT_TRUE(std::holds_alternative<double>(
        t[{"s", "f"}].data));
    EXPECT_TRUE(std::holds_alternative<bool>(
        t[{"s", "flag"}].data));
    EXPECT_TRUE(std::holds_alternative<std::string>(
        t[{"s", "name"}].data));
}

TEST(ConfigWrapper, MissingRequiredThrows) {
    WrapperFixture f;
    EXPECT_THROW(f.w.get("absent"), ConfigError);
    EXPECT_THROW(f.w.getInt("absent"), ConfigError);
}

TEST(ConfigWrapper, DefaultNoneNotRecorded) {
    WrapperFixture f;
    auto r = f.w.getOr("absent", std::nullopt);
    EXPECT_FALSE(r.has_value());
    EXPECT_TRUE(f.tracking->empty());
}

TEST(ConfigWrapper, DefaultValueReturnedAndRecorded) {
    WrapperFixture f;
    auto r = f.w.getOr("absent", std::optional<std::string>{"dflt"});
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(*r, "dflt");
    ASSERT_EQ(f.tracking->size(), 1u);
    EXPECT_TRUE(std::holds_alternative<std::string>(
        (*f.tracking)[{"s", "absent"}].data));
}

TEST(ConfigWrapper, PresentOptionIgnoresDefault) {
    WrapperFixture f;
    auto r = f.w.getOr("name", std::optional<std::string>{"dflt"});
    EXPECT_EQ(*r, "test");
}

TEST(ConfigWrapper, IntRangeChecks) {
    WrapperFixture f;
    EXPECT_EQ(f.w.getInt("num", 0, 20), 10);
    EXPECT_THROW(f.w.getInt("num", 11, 20), ConfigError);
    EXPECT_THROW(f.w.getInt("num", 0, 9), ConfigError);
}

TEST(ConfigWrapper, FloatAboveBelow) {
    WrapperFixture f;
    // f = 2.5
    EXPECT_DOUBLE_EQ(f.w.getFloat("f", std::nullopt, std::nullopt, 2.0,
                                  3.0),
                     2.5);
    EXPECT_THROW(f.w.getFloat("f", std::nullopt, std::nullopt, 2.5,
                              std::nullopt),
                 ConfigError);
    EXPECT_THROW(f.w.getFloat("f", std::nullopt, std::nullopt, std::nullopt,
                              2.5),
                 ConfigError);
}

TEST(ConfigWrapper, NoteValidFalseSkipsTracking) {
    WrapperFixture f;
    f.w.getInt("num", std::nullopt, std::nullopt, false);
    EXPECT_TRUE(f.tracking->empty());
}

TEST(ConfigWrapper, ChoiceAccess) {
    WrapperFixture f;
    std::vector<std::pair<std::string, int>> choices = {
        {"spi", 0}, {"uart", 1}, {"can", 2}};
    EXPECT_EQ(f.w.getChoice("mode", choices), 0);
    EXPECT_THROW(f.w.getChoice("name", choices), ConfigError);
    // Fallback key lookup.
    auto r = f.w.getChoiceOr("absent", choices,
                             std::optional<std::string>{"uart"});
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(*r, 1);
    EXPECT_THROW(f.w.getChoiceOr("absent", choices,
                                 std::optional<std::string>{}),
                 ConfigError);
    // The parsed KEY (not the mapped value) is tracked.
    ASSERT_TRUE(f.tracking->count({"s", "mode"}));
    EXPECT_TRUE(std::holds_alternative<std::string>(
        (*f.tracking)[{"s", "mode"}].data));
}

TEST(ConfigWrapper, ListAccess) {
    WrapperFixture f;
    EXPECT_EQ(f.w.getList("items"),
              (std::vector<std::string>{"a", "b", "c"}));
    EXPECT_EQ(f.w.getIntList("nums"),
              (std::vector<int64_t>{1, 2, 3}));
    EXPECT_THROW(f.w.getIntList("nums", ",", 2), ConfigError);
    EXPECT_EQ(f.w.getIntList("nums", ",", 3).size(), 3u);
}

TEST(ConfigWrapper, PrefixAccessors) {
    ConfigFile fc = parse("[alpha]\nx=1\n[alpine]\ny=2\n[beta]\nz=3\n");
    auto tracking = std::make_shared<ConfigAccessTracking>();
    ConfigWrapper w(nullptr, &fc, tracking, "alpha");
    // hasSection is file-wide, not prefix-scoped.
    EXPECT_TRUE(w.hasSection("alpine"));
    EXPECT_TRUE(w.hasSection("beta"));
    EXPECT_FALSE(w.hasSection("gamma"));
    auto sections = w.getPrefixSections("alp");
    ASSERT_EQ(sections.size(), 2u);
    EXPECT_EQ(sections[0].getName(), "alpha");
    EXPECT_EQ(sections[1].getName(), "alpine");
}

TEST(ConfigWrapper, DeprecateRequiresConfigObject) {
    WrapperFixture f;
    f.fc.set("s", "old_opt", "x");
    EXPECT_THROW(f.w.deprecate("old_opt"), ConfigError);
}

// -- ConfigValidator ---------------------------------------------------------------

TEST(ConfigValidator, UnusedSectionAndOptionDetected) {
    ConfigFile fc = parse("[used]\na=1\n[unused]\nb=2\n");
    ConfigValidator v;
    auto tracking = v.startAccessTracking(ConfigFile{});
    ConfigWrapper w(nullptr, &fc, tracking, "used");
    w.get("a");
    // 'unused' section never accessed -> error.
    EXPECT_THROW(v.checkUnused(fc, {{"used", ""}}), ConfigError);
}

TEST(ConfigValidator, AccessedOptionPasses) {
    ConfigFile fc = parse("[used]\na=1\nb=2\n");
    ConfigValidator v;
    auto tracking = v.startAccessTracking(ConfigFile{});
    ConfigWrapper w(nullptr, &fc, tracking, "used");
    w.get("a");
    w.getInt("b");
    EXPECT_NO_THROW(v.checkUnused(fc, {{"used", ""}}));
}

TEST(ConfigValidator, AutosaveOptionsExempt) {
    ConfigFile autosave = parse("[used]\nsaved = 1\n");
    ConfigFile fc = parse("[used]\na=1\nsaved=1\n");
    ConfigValidator v;
    auto tracking = v.startAccessTracking(autosave);
    ConfigWrapper w(nullptr, &fc, tracking, "used");
    w.get("a");
    // 'saved' is an autosave option -> exempt from unused check.
    EXPECT_NO_THROW(v.checkUnused(fc, {{"used", ""}}));
}

TEST(ConfigValidator, StatusSettingsReflectsAccess) {
    ConfigFile fc = parse("[s]\na=1\n");
    ConfigValidator v;
    auto tracking = v.startAccessTracking(ConfigFile{});
    ConfigWrapper w(nullptr, &fc, tracking, "s");
    w.get("A"); // option names are case-insensitive
    StatusMap st = v.getStatus();
    auto it = st.items.find("settings");
    ASSERT_NE(it, st.items.end());
    // Keys are lowercased.
    const StatusMap& settings =
        *std::get<std::unique_ptr<StatusMap>>(it->second.data);
    ASSERT_TRUE(settings.items.count("s"));
    const StatusMap& sec =
        *std::get<std::unique_ptr<StatusMap>>(
            settings.items.at("s").data);
    EXPECT_TRUE(sec.items.count("a"));
}

// -- PrinterConfig / autosave ---------------------------------------------------------

namespace {

std::string withAutosave(const std::string& regular,
                         const std::string& autosave)
{
    return regular + std::string(kAutosaveHeader) + autosave;
}

bool hasFileMatching(const TempDir& td, const std::regex& re,
                     std::string* match = nullptr)
{
    for (const auto& de : std::filesystem::directory_iterator(td.str()))
    {
        std::string name = de.path().filename().string();
        if (std::regex_match(name, re))
        {
            if (match)
                *match = name;
            return true;
        }
    }
    return false;
}

} // namespace

TEST(PrinterConfig, ReadMainConfigParsesFile) {
    TempDir td;
    auto f = td.write("p.cfg", "[mcu]\nserial = /tmp/tty\n");
    PrinterConfig pc;
    ConfigWrapper w = pc.readMainConfig(f.string());
    auto sec = w.getSection("mcu");
    EXPECT_EQ(sec.get("serial"), "/tmp/tty");
}

TEST(PrinterConfig, AutosaveUpstreamFormatLoadsToEof) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        withAutosave("[mcu]\nserial = /tmp/tty\n",
                     "#*# [mcu]\n#*# saved_opt = 1\n"));
    PrinterConfig pc;
    ConfigWrapper w = pc.readMainConfig(f.string());

    auto sec = w.getSection("mcu");
    EXPECT_EQ(sec.get("serial"), "/tmp/tty");
    EXPECT_EQ(sec.get("saved_opt"), "1");
    ASSERT_TRUE(pc.autosave().autosaveFileconfig().hasSection("mcu"));
    EXPECT_EQ(pc.autosave().autosaveFileconfig().get("mcu", "saved_opt"),
              "1");
}

TEST(PrinterConfig, AutosaveModificationAfterHeaderIsCorrupt) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        withAutosave("[mcu]\nserial = /tmp/tty\n",
                     "#*# [mcu]\nnot_prefixed = 1\n"));
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    EXPECT_TRUE(pc.autosave().autosaveFileconfig().sections().empty());
}

TEST(PrinterConfig, AutosaveMarkerInRegularDataIsCorrupt) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        withAutosave("[mcu]\nserial = /tmp/tty\n#*# stray regular comment\n",
                     "#*# [mcu]\n#*# saved_opt = 1\n"));
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    EXPECT_TRUE(pc.autosave().autosaveFileconfig().sections().empty());
}

TEST(PrinterConfig, AutosaveSetAndPendingStatus) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        withAutosave("[mcu]\nserial = /tmp/tty\n",
                     "#*# [mcu]\n#*# saved_opt = 1\n"));
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");
    EXPECT_TRUE(pc.autosave().savePending());
    StatusMap st = pc.getStatus();
    ASSERT_TRUE(std::holds_alternative<bool>(
        st.items.at("save_config_pending").data));
    EXPECT_TRUE(std::get<bool>(
                    st.items.at("save_config_pending").data));
}

TEST(PrinterConfig, SaveConfigCreatesInitialAutosaveBlock) {
    TempDir td;
    auto f = td.write("p.cfg", "[mcu]\nserial = /tmp/tty\n");
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    bool restarted = false;
    std::string err;
    ASSERT_TRUE(pc.autosave().saveConfig(
        f.string(), [&] { restarted = true; }, err))
        << err;
    EXPECT_TRUE(restarted);

    std::string expected =
        "[mcu]\nserial = /tmp/tty\n\n"
        "#*# <---------------------- SAVE_CONFIG ---------------------->\n"
        "#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n"
        "#*#\n"
        "#*# [mcu]\n"
        "#*# new_opt = 42\n";
    EXPECT_EQ(ConfigFileReader::readConfigFile(f.string()), expected);
}

TEST(PrinterConfig, SaveConfigWithoutAutosaveSectionsIsNoop) {
    TempDir td;
    std::string original = "[mcu]\nserial = /tmp/tty\n";
    auto f = td.write("p.cfg", original);
    PrinterConfig pc;
    pc.readMainConfig(f.string());

    bool restarted = false;
    std::string err;
    EXPECT_TRUE(pc.autosave().saveConfig(
        f.string(), [&] { restarted = true; }, err));
    EXPECT_FALSE(restarted);
    EXPECT_EQ(ConfigFileReader::readConfigFile(f.string()), original);
}

TEST(PrinterConfig, SaveConfigRoundTripAndUpstreamBackupName) {
    TempDir td;
    std::string original = withAutosave(
        "[mcu]\nserial = /tmp/tty\n",
        "#*# [mcu]\n#*# saved_opt = 1\n");
    auto f = td.write("p.cfg", original);
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    bool restarted = false;
    std::string err;
    ASSERT_TRUE(pc.autosave().saveConfig(
        f.string(), [&] { restarted = true; }, err))
        << err;
    EXPECT_TRUE(restarted);
    // Upstream leaves status_save_pending set until the requested restart
    // exits the process.
    EXPECT_TRUE(pc.autosave().savePending());

    std::string written = ConfigFileReader::readConfigFile(f.string());
    EXPECT_NE(written.find("#*# [mcu]\n#*# saved_opt = 1\n"
                           "#*# new_opt = 42\n"),
              std::string::npos);
    EXPECT_EQ(written.find("</---------------------- SAVE_CONFIG"),
              std::string::npos);

    PrinterConfig pc2;
    ConfigWrapper w2 = pc2.readMainConfig(f.string());
    auto sec = w2.getSection("mcu");
    EXPECT_EQ(sec.get("new_opt"), "42");
    EXPECT_EQ(sec.get("saved_opt"), "1");
    EXPECT_EQ(sec.get("serial"), "/tmp/tty");

    std::string backupName;
    EXPECT_TRUE(hasFileMatching(
        td, std::regex(R"(p-[0-9]{8}_[0-9]{6}\.cfg)"), &backupName));
    EXPECT_FALSE(std::filesystem::exists(td.str() + "/p_autosave.cfg"));
    if (!backupName.empty())
    {
        EXPECT_EQ(ConfigFileReader::readConfigFile(td.str() + "/" + backupName),
                  original);
    }
}

TEST(PrinterConfig, SaveConfigNonCfgBackupName) {
    TempDir td;
    auto f = td.write("printer", "[mcu]\nserial = /tmp/tty\n");
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    std::string err;
    ASSERT_TRUE(pc.autosave().saveConfig(f.string(), {}, err)) << err;
    EXPECT_TRUE(hasFileMatching(
        td, std::regex(R"(printer-[0-9]{8}_[0-9]{6})")));
    EXPECT_FALSE(std::filesystem::exists(td.str() + "/printer_autosave"));
}

TEST(PrinterConfig, SaveConfigCommandWritesFileAndRequestsRestart) {
    TempDir td;
    auto f = td.write("p.cfg", "[mcu]\nserial = /tmp/tty\n");

    Reactor reactor;
    StartArgs args{.configFile = f.string()};
    Printer printer(reactor, args);
    addEarlyPrinterObjects(printer);
    PrinterConfig pc(&printer);
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    printer.sendEvent("klippy:ready");
    auto gobj = printer.lookupObject("gcode", nullptr);
    auto* gcode = dynamic_cast<GcodeDispatch*>(gobj.get());
    ASSERT_NE(gcode, nullptr);
    gcode->processCommands({"SAVE_CONFIG"}, true);

    ASSERT_TRUE(printer.runResult().has_value());
    EXPECT_EQ(*printer.runResult(), exit_reason::kRestart);
    EXPECT_NE(ConfigFileReader::readConfigFile(f.string())
                  .find("#*# new_opt = 42\n"),
              std::string::npos);
}

TEST(PrinterConfig, SaveConfigStripsDuplicateRegularOptionsAndContinuations) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        "[mcu]\n"
        "serial = /tmp/tty\n"
        "position = stale\n"
        "    stale_continuation\n"
        "multi = stale\n"
        "    stale_line2\n"
        "[other]\n"
        "x = 1\n");
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "position", "9");
    pc.autosave().set("mcu", "multi", "new\ncont");

    std::string err;
    ASSERT_TRUE(pc.autosave().saveConfig(f.string(), {}, err)) << err;
    std::string written = ConfigFileReader::readConfigFile(f.string());
    EXPECT_NE(written.find("#position = stale\n"
                           "#    stale_continuation\n"
                           "#multi = stale\n"
                           "#    stale_line2\n"),
              std::string::npos);
    EXPECT_NE(written.find("#*# multi = new\n#*# \tcont\n"),
              std::string::npos);

    PrinterConfig pc2;
    ConfigWrapper w = pc2.readMainConfig(f.string());
    auto sec = w.getSection("mcu");
    EXPECT_EQ(sec.get("position"), "9");
    EXPECT_EQ(sec.get("multi"), "new\ncont");
    EXPECT_EQ(sec.get("serial"), "/tmp/tty");
}

TEST(PrinterConfig, SaveConfigTempPathBlockedLeavesEverythingUntouched) {
    TempDir td;
    const std::string original = "[mcu]\nserial = /tmp/tty\n";
    auto f = td.write("p.cfg", original);
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    // Block the temp file: upstream opens <base>_autosave.cfg for writing
    // before any rename, so a directory at that path fails the write while
    // leaving the original config and no backup behind.
    std::filesystem::create_directory(td.str() + "/p_autosave.cfg");

    bool restarted = false;
    std::string err;
    EXPECT_FALSE(pc.autosave().saveConfig(
        f.string(), [&] { restarted = true; }, err));
    EXPECT_EQ(err, "Unable to write config file during SAVE_CONFIG");
    EXPECT_FALSE(restarted);
    EXPECT_EQ(ConfigFileReader::readConfigFile(f.string()), original);
    EXPECT_FALSE(hasFileMatching(
        td, std::regex(R"(p-[0-9]{8}_[0-9]{6}\.cfg)")));
}

TEST(PrinterConfig, SaveConfigMissingOriginalFailsCleanly) {
    TempDir td;
    auto f = td.write("p.cfg", "[mcu]\nserial = /tmp/tty\n");
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    bool restarted = false;
    std::string err;
    EXPECT_FALSE(pc.autosave().saveConfig(
        td.str() + "/nonexistent/p.cfg",
        [&] { restarted = true; }, err));
    EXPECT_EQ(err, "Unable to read existing config on SAVE_CONFIG");
    EXPECT_FALSE(restarted);
    // The real config file is untouched.
    EXPECT_EQ(ConfigFileReader::readConfigFile(f.string()),
              "[mcu]\nserial = /tmp/tty\n");
}

TEST(PrinterConfig, SaveConfigIncludeConflictFailsBeforeReplacingFile) {
    TempDir td;
    td.write("inc.cfg", "[mcu]\nnew_opt = included\n");
    std::string original =
        "[mcu]\nserial = /tmp/tty\n[include inc.cfg]\n";
    auto f = td.write("p.cfg", original);
    PrinterConfig pc;
    pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");

    bool restarted = false;
    std::string err;
    EXPECT_FALSE(pc.autosave().saveConfig(
        f.string(), [&] { restarted = true; }, err));
    EXPECT_EQ(err, "SAVE_CONFIG section 'mcu' option 'new_opt' conflicts "
                   "with included value");
    EXPECT_FALSE(restarted);
    EXPECT_EQ(ConfigFileReader::readConfigFile(f.string()), original);
    EXPECT_FALSE(std::filesystem::exists(td.str() + "/p_autosave.cfg"));
}

} // namespace
} // namespace tether::klipper::host
