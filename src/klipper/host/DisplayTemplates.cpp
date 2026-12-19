// DisplayTemplates.cpp — master port of the template-storage half of
// klippy/extras/display/display.py (pinned Klipper commit ce7002b).

#include "tether/klipper/host/DisplayTemplates.hpp"

#include <algorithm>
#include <cctype>
#include <format>
#include <stdexcept>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/Printer.hpp"

namespace tether::klipper::host {
namespace {

std::vector<std::string> splitWords(const std::string& s)
{
    std::vector<std::string> out;
    size_t i = 0;
    while (i < s.size()) {
        while (i < s.size() &&
               std::isspace(static_cast<unsigned char>(s[i])))
            ++i;
        size_t j = i;
        while (j < s.size() &&
               !std::isspace(static_cast<unsigned char>(s[j])))
            ++j;
        if (j > i)
            out.emplace_back(s.substr(i, j - i));
        i = j;
    }
    return out;
}

PrinterGCodeMacro* loadGcodeMacro(ConfigWrapper& config)
{
    auto obj = config.getPrinter()->loadObject(config, "gcode_macro");
    auto* gcm = dynamic_cast<PrinterGCodeMacro*>(obj.get());
    if (gcm == nullptr)
        throw ConfigError("gcode_macro object has unexpected type");
    return gcm;
}

} // namespace

// ---------------------------------------------------------------------------
// DisplayTemplate
// ---------------------------------------------------------------------------

DisplayTemplate::DisplayTemplate(ConfigWrapper& config,
                                 PrinterGCodeMacro& gcodeMacro)
{
    const auto words = splitWords(config.getName());
    if (words.size() != 2)
        throw ConfigError("Section name '" + config.getName() +
                          "' is not valid");
    name_ = words[1];
    // param_* options -> ast.literal_eval values (upstream stores them
    // under the full lowercase option name, e.g. 'param_heater_name').
    for (const auto& option : config.getPrefixOptions("param_")) {
        StatusValue literal;
        try {
            literal = parsePythonLiteral(config.get(option));
        } catch (const LiteralError& e) {
            throw ConfigError("Option '" + option + "' in section '" +
                              config.getName() +
                              "' is not a valid literal: " + e.what());
        }
        params_[option] = std::move(literal);
    }
    templateName_ = gcodeMacro.loadTemplate(config, "text");
}

// ---------------------------------------------------------------------------
// DisplayGroup
// ---------------------------------------------------------------------------

DisplayGroup::DisplayGroup(ConfigWrapper& config, const std::string& name,
                           std::vector<ConfigWrapper> dataConfigs,
                           PrinterGCodeMacro& gcodeMacro)
    : name_(name)
{
    // Parse (row, col) positions and sort items by display position.
    struct Item {
        int row, col;
        ConfigWrapper cfg;
    };
    std::vector<Item> items;
    items.reserve(dataConfigs.size());
    for (auto& c : dataConfigs) {
        const std::string pos = c.get("position");
        // upstream: [int(v.strip()) for v in pos.split(',')] unpacked
        // into exactly two values.
        const auto commaPos = pos.find(',');
        if (commaPos == std::string::npos ||
            pos.find(',', commaPos + 1) != std::string::npos)
            throw ConfigError("Unable to parse 'position' in section '" +
                              c.getName() + "'");
        auto trim = [](std::string_view s) {
            size_t b = s.find_first_not_of(" \t\r\n");
            size_t e = s.find_last_not_of(" \t\r\n");
            return b == std::string_view::npos
                       ? std::string()
                       : std::string(s.substr(b, e - b + 1));
        };
        int row = 0, col = 0;
        try {
            row = static_cast<int>(
                ConfigFile::parseInt(trim(pos.substr(0, commaPos))));
            col = static_cast<int>(
                ConfigFile::parseInt(trim(pos.substr(commaPos + 1))));
        } catch (...) {
            throw ConfigError("Unable to parse 'position' in section '" +
                              c.getName() + "'");
        }
        items.push_back({row, col, c});
    }
    std::stable_sort(items.begin(), items.end(),
                     [](const Item& a, const Item& b) {
                         return a.row != b.row ? a.row < b.row
                                               : a.col < b.col;
                     });
    for (auto& item : items) {
        // Upstream: `if c.get('text'):` — missing option is a config
        // error, empty text skips template loading.
        const std::string text = item.cfg.get("text");
        if (text.empty())
            continue;
        DisplayDataItem di;
        di.row = item.row;
        di.col = item.col;
        di.sectionName = item.cfg.getName();
        di.templateName =
            gcodeMacro.loadTemplate(item.cfg, "text");
        dataItems_.push_back(std::move(di));
    }
}

// ---------------------------------------------------------------------------
// PrinterDisplayTemplates
// ---------------------------------------------------------------------------

PrinterDisplayTemplates::PrinterDisplayTemplates(ConfigWrapper& config,
                                                 Printer* printer)
    : PrinterObject(printer)
{
    loadConfig(config);
}

void PrinterDisplayTemplates::loadConfig(ConfigWrapper& config)
{
    Printer* printer = config.getPrinter();
    PrinterGCodeMacro* gcodeMacro = loadGcodeMacro(config);

    // Load default display config file (upstream reads
    // klippy/extras/display/display.cfg via configfile.read_config).
    ConfigFile fc = ConfigFileReader::buildFileconfig(
        defaultDisplayConfig(), "display.cfg");
    // The ConfigFile must outlive the section wrappers — keep it in a
    // stable deque member (same pattern as temperature_sensors.cfg).
    defaultConfigs_.push_back(std::move(fc));
    ConfigFile* stored_fc = &defaultConfigs_.back();
    auto tracking =
        printer->configObject()
            ? printer->configObject()->accessTracking()
            : ConfigAccessTrackingPtr{};
    ConfigWrapper dconfig(printer, stored_fc, tracking, "",
                          printer->configObject().get());

    // -- display_template sections -------------------------------------
    auto dtMain = config.getPrefixSections("display_template ");
    std::map<std::string, bool> dtMainNames;
    for (auto& c : dtMain)
        dtMainNames[c.getName()] = true;
    std::vector<ConfigWrapper> dtAll = dtMain;
    for (auto& c : dconfig.getPrefixSections("display_template ")) {
        if (!dtMainNames.count(c.getName()))
            dtAll.push_back(c);
    }
    for (auto& c : dtAll) {
        auto dt = std::make_unique<DisplayTemplate>(c, *gcodeMacro);
        displayTemplates_[dt->name()] = std::move(dt);
    }

    // -- display_data sections ------------------------------------------
    auto ddMain = config.getPrefixSections("display_data ");
    std::map<std::string, bool> ddMainNames;
    for (auto& c : ddMain)
        ddMainNames[c.getName()] = true;
    std::vector<ConfigWrapper> ddAll = ddMain;
    for (auto& c : dconfig.getPrefixSections("display_data ")) {
        if (!ddMainNames.count(c.getName()))
            ddAll.push_back(c);
    }
    std::map<std::string, std::vector<ConfigWrapper>> groups;
    for (auto& c : ddAll) {
        const auto words = splitWords(c.getName());
        if (words.size() != 3)
            throw ConfigError("Section name '" + c.getName() +
                              "' is not valid");
        groups[words[1]].push_back(c);
    }
    for (auto& [groupName, dataConfigs] : groups) {
        auto dg = std::make_unique<DisplayGroup>(config, groupName,
                                                 dataConfigs,
                                                 *gcodeMacro);
        displayDataGroups_[dg->name()] = std::move(dg);
    }

    // -- display_glyph sections ------------------------------------------
    const std::string dgPrefix = "display_glyph ";
    auto dgMain = config.getPrefixSections(dgPrefix);
    std::map<std::string, bool> dgMainNames;
    for (auto& c : dgMain)
        dgMainNames[c.getName()] = true;
    std::vector<ConfigWrapper> dgAll = dgMain;
    for (auto& c : dconfig.getPrefixSections(dgPrefix)) {
        if (!dgMainNames.count(c.getName()))
            dgAll.push_back(c);
    }
    for (auto& dg : dgAll) {
        const std::string glyphName = dg.getName().substr(dgPrefix.size());
        // Upstream stores icons[glyph_name][variant] = tuple; a StatusList
        // preserves the tuple shape for the later display phase.
        if (dg.fileconfig()->hasOption(dg.getName(), "data")) {
            const std::string data = dg.get("data");
            auto idata = parseGlyph(dg, glyphName, data, 16, 16);
            // icon16x16 = (high bytes, low bytes) of each 16-bit row.
            StatusList icon1, icon2;
            for (const auto& bitsVal : idata.items) {
                int64_t bits = 0;
                if (const auto* i = std::get_if<int64_t>(&bitsVal.data))
                    bits = *i;
                else if (const auto* d = std::get_if<double>(&bitsVal.data))
                    bits = static_cast<int64_t>(*d);
                icon1.items.push_back(statusInt((bits >> 8) & 0xff));
                icon2.items.push_back(statusInt(bits & 0xff));
            }
            StatusList pair_;
            pair_.items.push_back(statusArray(std::move(icon1)));
            pair_.items.push_back(statusArray(std::move(icon2)));
            StatusMap& entry = displayGlyphs_[glyphName];
            entry.items["icon16x16"] = statusArray(std::move(pair_));
        }
        if (dg.fileconfig()->hasOption(dg.getName(), "hd44780_data")) {
            // upstream: dg.getint('hd44780_slot', minval=0, maxval=7)
            const int64_t slot =
                dg.getInt("hd44780_slot", 0, 7);
            const std::string data = dg.get("hd44780_data");
            auto idata = parseGlyph(dg, glyphName, data, 5, 8);
            // upstream: (slot, idata) tuple — slot int + idata list.
            StatusList pair_;
            pair_.items.push_back(statusInt(slot));
            pair_.items.push_back(statusArray(std::move(idata)));
            StatusMap& entry = displayGlyphs_[glyphName];
            entry.items["icon5x8"] = statusArray(std::move(pair_));
        }
    }
}

StatusList PrinterDisplayTemplates::parseGlyph(
    ConfigWrapper& config, const std::string& glyphName,
    const std::string& data, int width, int height)
{
    StatusList glyphData;
    size_t pos = 0;
    while (pos <= data.size()) {
        size_t nl = data.find('\n', pos);
        std::string line = data.substr(
            pos, nl == std::string::npos ? std::string::npos
                                         : nl - pos);
        pos = (nl == std::string::npos) ? data.size() + 1 : nl + 1;
        // strip + replace '.'->'0', '*'->'1'
        size_t b = line.find_first_not_of(" \t\r");
        size_t e = line.find_last_not_of(" \t\r");
        if (b == std::string::npos)
            continue;
        line = line.substr(b, e - b + 1);
        for (char& c : line) {
            if (c == '.')
                c = '0';
            else if (c == '*')
                c = '1';
        }
        if (line.empty())
            continue;
        if (static_cast<int>(line.size()) != width ||
            line.find_first_not_of("01") != std::string::npos)
            throw ConfigError("Invalid glyph line in " + glyphName);
        glyphData.items.push_back(statusInt(
            static_cast<int64_t>(std::stoll(line, nullptr, 2))));
    }
    if (static_cast<int>(glyphData.items.size()) != height)
        throw ConfigError("Glyph " + glyphName + " incorrect lines");
    return glyphData;
}

std::optional<
    std::pair<std::string, std::map<std::string, StatusValue>>>
PrinterDisplayTemplates::resolveTemplate(const std::string& name) const
{
    auto it = displayTemplates_.find(name);
    if (it == displayTemplates_.end())
        return std::nullopt;
    // StatusValue is move-only — deep-clone the param_* defaults.
    std::map<std::string, StatusValue> params;
    for (const auto& [k, v] : it->second->params())
        params[k] = cloneStatusValue(v);
    return std::pair{it->second->templateName(), std::move(params)};
}

std::shared_ptr<PrinterDisplayTemplates>
lookupDisplayTemplates(ConfigWrapper& config)
{
    Printer* printer = config.getPrinter();
    auto existing = printer->lookupObject("display_template", nullptr);
    auto* dt = dynamic_cast<PrinterDisplayTemplates*>(existing.get());
    if (dt != nullptr)
        return std::static_pointer_cast<PrinterDisplayTemplates>(existing);
    auto created =
        std::make_shared<PrinterDisplayTemplates>(config, printer);
    printer->addObject("display_template", created);
    return created;
}

// ---------------------------------------------------------------------------
// Embedded upstream klippy/extras/display/display.cfg
// ---------------------------------------------------------------------------

const char* defaultDisplayConfig()
{
    return R"DISPLAY_CFG(# This file defines the default layout of the printer's lcd display.

# It is not necessary to edit this file to change the display.
# Instead, one may override any of the sections defined here by
# defining a section with the same name in the main printer.cfg config
# file.


######################################################################
# Helper macros for showing common screen values
######################################################################

[display_template _heater_temperature]
param_heater_name: "extruder"
text:
  {% if param_heater_name in printer %}
    {% set heater = printer[param_heater_name] %}
    # Show glyph
    {% if param_heater_name == "heater_bed" %}
      {% if heater.target %}
        {% set frame = (printer.toolhead.estimated_print_time|int % 2) + 1 %}
        ~bed_heat{frame}~
      {% else %}
        ~bed~
      {% endif %}
    {% else %}
      ~extruder~
    {% endif %}
    # Show temperature
    { "%3.0f" % (heater.temperature,) }
    # Optionally show target
    {% if heater.target and (heater.temperature - heater.target)|abs > 2 %}
      ~right_arrow~
      { "%0.0f" % (heater.target,) }
    {% endif %}
    ~degrees~
  {% endif %}

[display_template _fan_speed]
text:
  {% if 'fan' in printer %}
    {% set speed = printer.fan.speed %}
    {% if speed %}
      {% set frame = (printer.toolhead.estimated_print_time|int % 2) + 1 %}
      ~fan{frame}~
    {% else %}
      ~fan1~
    {% endif %}
    { "{:>4.0%}".format(speed) }
  {% endif %}

[display_template _printing_time]
text:
  {% set ptime = printer.idle_timeout.printing_time %}
  { "%02d:%02d" % (ptime // (60 * 60), (ptime // 60) % 60) }

[display_template _print_status]
text:
  {% if printer.display_status.message %}
    { printer.display_status.message }
  {% elif printer.idle_timeout.printing_time %}
    {% set pos = printer.toolhead.position %}
    { "X%-4.0fY%-4.0fZ%-5.2f" % (pos.x, pos.y, pos.z) }
  {% else %}
    Ready
  {% endif %}


######################################################################
# Default 16x4 display
######################################################################

[display_data _default_16x4 extruder]
position: 0, 0
text:
  {% set active_extruder = printer.toolhead.extruder %}
  { render("_heater_temperature", param_heater_name=active_extruder) }

[display_data _default_16x4 fan]
position: 0, 10
text: { render("_fan_speed") }

[display_data _default_16x4 heater_bed]
position: 1, 0
text: { render("_heater_temperature", param_heater_name="heater_bed") }

[display_data _default_16x4 speed_factor]
position: 1, 10
text:
  ~feedrate~
  { "{:>4.0%}".format(printer.gcode_move.speed_factor) }

[display_data _default_16x4 print_progress]
position: 2, 0
text: { "{:^10.0%}".format(printer.display_status.progress) }
[display_data _default_16x4 progress_bar]
position: 2, 1 # Draw graphical progress bar after text is written
text: { draw_progress_bar(2, 0, 10, printer.display_status.progress) }

[display_data _default_16x4 printing_time]
position: 2, 10
text: { "%6s" % (render("_printing_time").strip(),) }

[display_data _default_16x4 print_status]
position: 3, 0
text: { render("_print_status") }


######################################################################
# Alternative 16x4 layout for multi-extruders
######################################################################

[display_data _multiextruder_16x4 extruder]
position: 0, 0
text: { render("_heater_temperature", param_heater_name="extruder") }

[display_data _multiextruder_16x4 fan]
position: 0, 10
text: { render("_fan_speed") }

[display_data _multiextruder_16x4 extruder1]
position: 1, 0
text: { render("_heater_temperature", param_heater_name="extruder1") }

[display_data _multiextruder_16x4 print_progress]
position: 1, 10
text: { "{:^6.0%}".format(printer.display_status.progress) }
[display_data _multiextruder_16x4 progress_bar]
position: 1, 11 # Draw graphical progress bar after text is written
text: { draw_progress_bar(1, 10, 6, printer.display_status.progress) }

[display_data _multiextruder_16x4 heater_bed]
position: 2, 0
text: { render("_heater_temperature", param_heater_name="heater_bed") }

[display_data _multiextruder_16x4 printing_time]
position: 2, 10
text: { "%6s" % (render("_printing_time").strip(),) }

[display_data _multiextruder_16x4 print_status]
position: 3, 0
text: { render("_print_status") }


######################################################################
# Default 20x4 display
######################################################################

[display_data _default_20x4 extruder]
position: 0, 0
text: { render("_heater_temperature", param_heater_name="extruder") }

[display_data _default_20x4 heater_bed]
position: 0, 10
text: { render("_heater_temperature", param_heater_name="heater_bed") }

[display_data _default_20x4 extruder1]
position: 1, 0
text: { render("_heater_temperature", param_heater_name="extruder1") }

[display_data _default_20x4 fan]
position: 1, 10
text:
  {% if 'fan' in printer %}
    { "Fan {:^4.0%}".format(printer.fan.speed) }
  {% endif %}

[display_data _default_20x4 speed_factor]
position: 2, 0
text:
  ~feedrate~
  { "{:^4.0%}".format(printer.gcode_move.speed_factor) }

[display_data _default_20x4 print_progress]
position: 2, 8
text:
  {% if 'virtual_sdcard' in printer and printer.virtual_sdcard.progress %}
    ~sd~
  {% else %}
    ~usb~
  {% endif %}
  { "{:^4.0%}".format(printer.display_status.progress) }

[display_data _default_20x4 printing_time]
position: 2, 14
text:
  ~clock~
  { render("_printing_time") }

[display_data _default_20x4 print_status]
position: 3, 0
text: { render("_print_status") }


######################################################################
# Default 16x4 glyphs
######################################################################

[display_glyph extruder]
data:
  ................
  ................
  ..************..
  .....******.....
  ..************..
  .....******.....
  ..************..
  ................
  ....********....
  ....******.*....
  ....********....
  ................
  ......****......
  .......**.......
  ................
  ................

[display_glyph bed]
data:
  ................
  ................
  ................
  ................
  ................
  ................
  ................
  ................
  ................
  ................
  ................
  ...*********....
  ..*.........*...
  .*************..
  ................
  ................

[display_glyph bed_heat1]
data:
  ................
  ................
  ..*....*....*...
  .*....*....*....
  ..*....*....*...
  ...*....*....*..
  ..*....*....*...
  .*....*....*....
  ..*....*....*...
  ................
  ................
  ...*********....
  ..*.........*...
  .*************..
  ................
  ................

[display_glyph bed_heat2]
data:
  ................
  ................
  ..*....*....*...
  ...*....*....*..
  ..*....*....*...
  .*....*....*....
  ..*....*....*...
  ...*....*....*..
  ..*....*....*...
  ................
  ................
  ...*********....
  ..*.........*...
  .*************..
  ................
  ................

[display_glyph fan1]
data:
  ................
  ................
  ....***.........
  ...****....**...
  ...****...****..
  ....***..*****..
  .....*....****..
  .......**.......
  .......**.......
  ..****....*.....
  ..*****..***....
  ..****...****...
  ...**....****...
  .........***....
  ................
  ................

[display_glyph fan2]
data:
  ................
  ................
  .......****.....
  .......****.....
  .......***......
  ..**...**.......
  ..***...........
  ..****.**.****..
  ..****.**.****..
  ...........***..
  .......**...**..
  ......***.......
  .....****.......
  .....****.......
  ................
  ................

[display_glyph feedrate]
data:
  ................
  ................
  ***.***.***.**..
  *...*...*...*.*.
  **..**..**..*.*.
  *...*...*...*.*.
  *...***.***.**..
  ................
  **...*..***.***.
  *.*.*.*..*..*...
  **..***..*..**..
  *.*.*.*..*..*...
  *.*.*.*..*..***.
  ................
  ................
  ................

# In addition to the above glyphs, 16x4 displays also have the
# following hard-coded single character glyphs: right_arrow, degrees.


######################################################################
# Default 20x4 glyphs
######################################################################

[display_glyph extruder]
hd44780_slot: 0
hd44780_data:
  ..*..
  .*.*.
  .*.*.
  .*.*.
  .*.*.
  *...*
  *...*
  .***.

[display_glyph bed]
hd44780_slot: 1
hd44780_data:
  .....
  *****
  *.*.*
  *...*
  *.*.*
  *****
  .....
  .....

[display_glyph bed_heat1]
hd44780_slot: 1
hd44780_data:
  .*..*
  *..*.
  .*..*
  *..*.
  .....
  *****
  .....
  .....

[display_glyph bed_heat2]
hd44780_slot: 1
hd44780_data:
  *..*.
  .*..*
  *..*.
  .*..*
  .....
  *****
  .....
  .....

[display_glyph fan]
hd44780_slot: 2
hd44780_data:
  .....
  *..**
  **.*.
  ..*..
  .*.**
  **..*
  .....
  .....

[display_glyph feedrate]
hd44780_slot: 3
hd44780_data:
  ***..
  *....
  **...
  *.***
  ..*.*
  ..**.
  ..*.*
  .....

[display_glyph clock]
hd44780_slot: 4
hd44780_data:
  .....
  .***.
  *..**
  *.*.*
  *...*
  .***.
  .....
  .....

[display_glyph degrees]
hd44780_slot: 5
hd44780_data:
  .**..
  *..*.
  *..*.
  .**..
  .....
  .....
  .....
  .....

[display_glyph usb]
hd44780_slot: 6
hd44780_data:
  .***.
  .***.
  .***.
  *****
  *****
  *****
  ..*..
  ..*..

[display_glyph sd]
hd44780_slot: 6
hd44780_data:
  .....
  ..***
  .****
  *****
  *****
  *****
  *****
  .....

# In addition to the above glyphs, 20x4 displays also have the
# following hard-coded glyphs: right_arrow.
)DISPLAY_CFG";
}

} // namespace tether::klipper::host
