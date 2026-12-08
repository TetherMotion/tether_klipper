/**
 * @file test_klipper_host2_config.cpp
 * @brief Tests for the host2 config parser (KLIPPY-006).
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

#include <filesystem>
#include <fstream>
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

TEST(PrinterConfig, ReadMainConfigParsesFile) {
    TempDir td;
    auto f = td.write("p.cfg", "[mcu]\nserial = /tmp/tty\n");
    PrinterConfig pc;
    ConfigWrapper w = pc.readMainConfig(f.string());
    auto sec = w.getSection("mcu");
    EXPECT_EQ(sec.get("serial"), "/tmp/tty");
}

TEST(PrinterConfig, AutosaveSetAndPendingStatus) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        "[mcu]\nserial = /tmp/tty\n\n#*# <---------------------- SAVE_CONFIG "
        "---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The "
        "contents are auto-generated.\n#*#\n[mcu]\nsaved_opt = 1\n#*# </----"
        "------------------ SAVE_CONFIG ---------------------->\n");
    PrinterConfig pc;
    ConfigWrapper w = pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");
    EXPECT_TRUE(pc.autosave().savePending());
    StatusMap st = pc.getStatus();
    EXPECT_TRUE(std::holds_alternative<bool>(
        st.items.at("save_config_pending").data));
    EXPECT_TRUE(std::get<bool>(
                    st.items.at("save_config_pending").data));
}

TEST(PrinterConfig, AutosaveSaveConfigRoundTrip) {
    TempDir td;
    auto f = td.write(
        "p.cfg",
        "[mcu]\nserial = /tmp/tty\n\n#*# <---------------------- SAVE_CONFIG "
        "---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The "
        "contents are auto-generated.\n#*#\n[mcu]\nsaved_opt = 1\n#*# </----"
        "------------------ SAVE_CONFIG ---------------------->\n");
    PrinterConfig pc;
    ConfigWrapper w = pc.readMainConfig(f.string());
    pc.autosave().set("mcu", "new_opt", "42");
    bool restarted = false;
    std::string err;
    ASSERT_TRUE(pc.autosave().saveConfig(
        f.string(), [&] { restarted = true; }, err));
    EXPECT_TRUE(restarted);
    EXPECT_FALSE(pc.autosave().savePending());
    // Reload: autosave block now contains new_opt.
    PrinterConfig pc2;
    ConfigWrapper w2 = pc2.readMainConfig(f.string());
    auto sec = w2.getSection("mcu");
    EXPECT_EQ(sec.get("new_opt"), "42");
    EXPECT_EQ(sec.get("saved_opt"), "1");
    EXPECT_EQ(sec.get("serial"), "/tmp/tty");
    // A .bak-* backup was created.
    bool foundBackup = false;
    for (const auto& de : std::filesystem::directory_iterator(td.str()))
        if (de.path().filename().string().find(".bak-") !=
            std::string::npos)
            foundBackup = true;
    EXPECT_TRUE(foundBackup);
}

} // namespace
} // namespace tether::klipper::host
