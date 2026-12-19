// DisplayLcd.cpp — master port of upstream klippy/extras/display/display.py
// PrinterLCD + load_config (pinned Klipper commit ce7002b).
//
// '[display]' section -> PrinterLCD: LCD chip dispatch (LCD_chips),
// optional MenuManager for the bare 'display' section, display_status
// object, display_template groups, klippy:ready init, screen-update
// timer, and SET_DISPLAY_GROUP mux command.

#include "DisplayInternal.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/DisplayTemplates.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TemplateEngine.hpp"

namespace tether::klipper::host {
namespace {

constexpr double kRedrawTime = 0.500;
constexpr double kRedrawMinTime = 0.100;

/// UTF-8 codepoint count — upstream pos += len(text) counts characters,
/// not bytes.
int utf8CharCount(const std::string& s)
{
    int n = 0;
    for (unsigned char c : s) {
        if ((c & 0xc0) != 0x80)
            ++n;
    }
    return n;
}

double statusToDoubleLocal(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> double {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, bool>)
                return x ? 1. : 0.;
            else if constexpr (std::is_same_v<T, int64_t>)
                return static_cast<double>(x);
            else if constexpr (std::is_same_v<T, double>)
                return x;
            else if constexpr (std::is_same_v<T, std::string>)
                return std::stod(x);
            else
                throw std::runtime_error("draw_progress_bar argument "
                                         "is not numeric");
        },
        v.data);
}

} // namespace

// ---------------------------------------------------------------------------
// PrinterLCD
// ---------------------------------------------------------------------------

PrinterLCD::PrinterLCD(ConfigWrapper& config)
    : PrinterLCD(config, display::createLcdChip(config))
{
}

PrinterLCD::PrinterLCD(ConfigWrapper& config,
                       std::unique_ptr<LcdChip> lcdChip)
    : PrinterObject(config.getPrinter())
    , lcdChip_(std::move(lcdChip))
{
    printer_ = config.getPrinter();

    // Load menu (only for the primary 'display' section, upstream parity)
    const std::string name = config.getName();
    if (name == "display") {
        menu_ = std::make_shared<MenuManager>(config, *this);
        printer_->addObject("menu", menu_);
    }

    // Load display_status object
    printer_->loadObject(config, "display_status");

    // Configurable display (display_template/display_data/display_glyph)
    auto templatesObj = lookupDisplayTemplates(config);
    displayTemplates_ = templatesObj.get();
    lcdChip_->setGlyphs(displayTemplates_->displayGlyphs());

    std::string dgroup = "_default_16x4";
    if (lcdChip_->getDimensions().first == 20)
        dgroup = "_default_20x4";
    dgroup = config.getOr("display_group", dgroup).value_or(dgroup);
    auto& groups = displayTemplates_->displayDataGroups();
    auto it = groups.find(dgroup);
    if (it == groups.end())
        throw ConfigError("Unknown display_data group '" + dgroup + "'");
    showDataGroup_ = it->second.get();

    // gcode_macro for template renders
    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (gcodeMacro_ == nullptr)
        throw ConfigError("gcode_macro object has unexpected type");

    // Screen updating
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) {
            handleReady();
            return statusNull();
        });
    screenUpdateTimer_ = printer_->reactor().registerTimer(
        [this](double eventtime) { return screenUpdateEvent(eventtime); });

    // Register g-code commands
    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    auto* gcode = dynamic_cast<GcodeDispatch*>(gcodeObj.get());
    if (gcode != nullptr) {
        gcode->registerMuxCommand(
            "SET_DISPLAY_GROUP", "DISPLAY", name,
            [this](GcodeCommand& gcmd) { cmdSetDisplayGroup(gcmd); },
            "Set the active display group");
        if (name == "display") {
            gcode->registerMuxCommand(
                "SET_DISPLAY_GROUP", "DISPLAY", std::nullopt,
                [this](GcodeCommand& gcmd) { cmdSetDisplayGroup(gcmd); });
        }
    }
}

std::pair<int, int> PrinterLCD::getDimensions() const
{
    return lcdChip_->getDimensions();
}

void PrinterLCD::handleReady()
{
    lcdChip_->init();
    // Start screen update timer
    printer_->reactor().updateTimer(screenUpdateTimer_, Reactor::NOW);
}

double PrinterLCD::screenUpdateEvent(double eventtime)
{
    if (redrawRequestPending_) {
        redrawRequestPending_ = false;
        redrawTime_ = eventtime + kRedrawMinTime;
    }
    lcdChip_->clear();
    // update menu component
    if (menu_ != nullptr) {
        bool ret = menu_->screenUpdateEvent(eventtime);
        if (ret) {
            lcdChip_->flush();
            return eventtime + kRedrawTime;
        }
    }
    // Update normal display
    try {
        showDataGroup(eventtime);
    } catch (const std::exception& e) {
        printer_->log(std::string("Error during display screen update: ") +
                      e.what());
    } catch (...) {
        printer_->log("Error during display screen update");
    }
    lcdChip_->flush();
    if (redrawRequestPending_)
        return redrawTime_;
    return eventtime + kRedrawTime;
}

void PrinterLCD::requestRedraw()
{
    if (redrawRequestPending_)
        return;
    redrawRequestPending_ = true;
    printer_->reactor().updateTimer(screenUpdateTimer_, redrawTime_);
}

int PrinterLCD::drawText(int row, int col,
                         const std::string& mixedText, double eventtime)
{
    (void)eventtime;
    int pos = col;
    // upstream mixed_text.split('~') — even=text, odd=glyph name
    size_t start = 0;
    int index = 0;
    while (true) {
        size_t tilde = mixedText.find('~', start);
        std::string part = mixedText.substr(
            start, tilde == std::string::npos
                       ? std::string::npos
                       : tilde - start);
        if (index & 1) {
            // glyph
            pos += lcdChip_->writeGlyph(pos, row, part);
        } else {
            // text (upstream pos += len(text) — character count)
            lcdChip_->writeText(pos, row, part);
            pos += utf8CharCount(part);
        }
        ++index;
        if (tilde == std::string::npos)
            break;
        start = tilde + 1;
    }
    return pos;
}

std::string PrinterLCD::drawProgressBar(int row, int col, int width,
                                        double value)
{
    // upstream: pixels = -1 << int(width*8*(1.-value)+.5)
    //                    | (1 << (width*8-1)) | 1
    int w8 = width * 8;
    int k = static_cast<int>(w8 * (1. - value) + 0.5);
    for (int i = 0; i < width; ++i) {
        std::vector<uint8_t> data;
        data.reserve(16);
        data.push_back(0xff);
        uint8_t byte = 0;
        for (int j = 0; j < 8; ++j) {
            int bit = i * 8 + j;
            if (bit >= k || bit == 0 || bit == (w8 - 1))
                byte |= static_cast<uint8_t>(1u << j);
        }
        for (int r = 0; r < 14; ++r)
            data.push_back(byte);
        data.push_back(0xff);
        lcdChip_->writeGraphics(col + width - 1 - i, row, data);
    }
    return "";
}

/// Upstream DisplayGroup.show — render each data item through the
/// gcode_macro template engine with draw_progress_bar + render
/// callables in the shared context.
void PrinterLCD::showDataGroup(double eventtime)
{
    if (showDataGroup_ == nullptr)
        return;
    const auto& items = showDataGroup_->dataItems();
    if (items.empty())
        throw std::runtime_error("display_data group has no items");

    TemplateRenderInput input;
    input.printerStatus = gcodeMacro_->statusSource();
    input.actions = gcodeMacro_->templateActions();
    input.includeMacroParams = false;
    input.exposeRenderCallable = true;
    input.eventTime = eventtime;
    input.resolveDisplayTemplate =
        [this](const std::string& name) {
            return displayTemplates_->resolveTemplate(name);
        };

    TemplateCallable dpb;
    dpb.argNames = {"row", "col", "width", "value"};
    dpb.invoke = [this](const std::vector<StatusValue>& args,
                        const StatusMap&) -> StatusValue {
        int row = static_cast<int>(statusToDoubleLocal(args[0]));
        int col = static_cast<int>(statusToDoubleLocal(args[1]));
        int width = static_cast<int>(statusToDoubleLocal(args[2]));
        double value = statusToDoubleLocal(args[3]);
        drawProgressBar(row, col, width, value);
        return statusString("");
    };
    TemplateContextEntry dpbEntry;
    dpbEntry.name = "draw_progress_bar";
    dpbEntry.callable = std::move(dpb);
    input.extraContext.push_back(std::move(dpbEntry));

    for (const auto& item : items) {
        auto rendered = gcodeMacro_->engine().render(item.templateName,
                                                     input);
        if (!rendered)
            throw CommandError("Error evaluating '" + item.sectionName +
                               "': " + rendered.error().message());
        std::string text = *rendered;
        // upstream text.replace('\n', '')
        text.erase(std::remove(text.begin(), text.end(), '\n'),
                   text.end());
        drawText(item.row, item.col, text, eventtime);
    }
}

void PrinterLCD::cmdSetDisplayGroup(GcodeCommand& gcmd)
{
    const std::string group = gcmd.get("GROUP");
    auto& groups = displayTemplates_->displayDataGroups();
    auto it = groups.find(group);
    if (it == groups.end())
        throw CommandError("Unknown display_data group '" + group + "'");
    showDataGroup_ = it->second.get();
}

void registerDisplayModules(ModuleRegistry& registry)
{
    // Upstream display.load_config -> PrinterLCD (bare '[display]').
    registry.registerModule(
        "display", ModuleKind::Singleton,
        [](ConfigWrapper& config) -> std::shared_ptr<PrinterObject> {
            return std::make_shared<PrinterLCD>(config);
        });
}

} // namespace tether::klipper::host
