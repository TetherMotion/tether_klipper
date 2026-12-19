#pragma once

/**
 * @file DisplayTemplates.hpp
 * @brief Master port of the template-storage half of upstream
 *        klippy/extras/display/display.py (pinned Klipper commit
 *        ce7002b): [display_template], [display_data], and
 *        [display_glyph] config sections plus the bundled display.cfg
 *        defaults, registered lazily as the 'display_template' printer
 *        object by lookupDisplayTemplates().
 *
 * Scope note (KLIPPY-041): this provides everything output_pin's
 * PrinterTemplateEvaluator and the fan modules need.  DisplayGroup::show
 * (which needs a physical display object) is deferred to the display
 * module phase (KLIPPY plan 20.4); groups store their parsed items only.
 */

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class GcodeMacroUnused;
class Printer;
class PrinterGCodeMacro;

/// Upstream display.DisplayTemplate — one [display_template <name>]
/// section: param_* literal defaults plus a 'text' jinja template.
class DisplayTemplate {
public:
    DisplayTemplate(ConfigWrapper& config, PrinterGCodeMacro& gcodeMacro);

    const std::string& name() const { return name_; }
    /// Upstream get_params (param_* option -> literal value).
    const std::map<std::string, StatusValue>& params() const
    {
        return params_;
    }
    /// Upstream template name ("<section>:text") in the gcode_macro
    /// engine.
    const std::string& templateName() const { return templateName_; }

private:
    std::string name_;
    std::map<std::string, StatusValue> params_;
    std::string templateName_;
};

/// One parsed [display_data <group> <item>] entry (upstream stores
/// (row, col, TemplateWrapper); the template is kept by name here).
struct DisplayDataItem {
    int row = 0;
    int col = 0;
    std::string sectionName;
    std::string templateName;
};

/// Upstream display.DisplayGroup — items sorted by (row, col).
/// show() is deferred (needs a display object; phase 20.4).
class DisplayGroup {
public:
    DisplayGroup(ConfigWrapper& config, const std::string& name,
                 std::vector<ConfigWrapper> dataConfigs,
                 PrinterGCodeMacro& gcodeMacro);

    const std::string& name() const { return name_; }
    const std::vector<DisplayDataItem>& dataItems() const
    {
        return dataItems_;
    }

private:
    std::string name_;
    std::vector<DisplayDataItem> dataItems_;
};

/// Upstream display.PrinterDisplayTemplate — the 'display_template'
/// printer object holding all templates/groups/glyphs.
class PrinterDisplayTemplates : public PrinterObject {
public:
    PrinterDisplayTemplates(ConfigWrapper& config, Printer* printer);

    /// Upstream get_display_templates: name -> DisplayTemplate.
    const std::map<std::string, std::unique_ptr<DisplayTemplate>>&
    displayTemplates() const
    {
        return displayTemplates_;
    }
    /// Upstream get_display_data_groups.
    const std::map<std::string, std::unique_ptr<DisplayGroup>>&
    displayDataGroups() const
    {
        return displayDataGroups_;
    }
    /// Upstream get_display_glyphs (nested maps preserved).
    const std::map<std::string, StatusMap>& displayGlyphs() const
    {
        return displayGlyphs_;
    }

    /**
     * @brief Resolve a display_template name to (jinja template name,
     * param_* defaults) for TemplateEngine's `render` callable.
     */
    std::optional<std::pair<std::string, std::map<std::string, StatusValue>>>
    resolveTemplate(const std::string& name) const;

private:
    void loadConfig(ConfigWrapper& config);
    /// Upstream _parse_glyph.
    StatusList parseGlyph(ConfigWrapper& config,
                          const std::string& glyphName,
                          const std::string& data, int width, int height);

    /// Stable storage for the parsed display.cfg fileconfig.
    std::deque<ConfigFile> defaultConfigs_;
    std::map<std::string, std::unique_ptr<DisplayTemplate>>
        displayTemplates_;
    std::map<std::string, std::unique_ptr<DisplayGroup>>
        displayDataGroups_;
    std::map<std::string, StatusMap> displayGlyphs_;
};

/// Upstream display.lookup_display_templates: lazily create and return
/// the 'display_template' printer object.
std::shared_ptr<PrinterDisplayTemplates>
lookupDisplayTemplates(ConfigWrapper& config);

/// Embedded upstream klippy/extras/display/display.cfg content.
const char* defaultDisplayConfig();

} // namespace tether::klipper::host
