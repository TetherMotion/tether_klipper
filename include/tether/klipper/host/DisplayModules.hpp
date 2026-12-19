#pragma once

/**
 * @file DisplayModules.hpp
 * @brief Master port of the LCD display half of upstream
 *        klippy/extras/display/ (pinned Klipper commit ce7002b):
 *        display.py's PrinterLCD ('[display]' section), the LCD chip
 *        drivers (hd44780, hd44780_spi, aip31068_spi, st7920,
 *        emulated_st7920, uc1701, ssd1306, sh1106), the font8x14 glyph
 *        data, menu.py's MenuManager/menu item classes, and
 *        menu_keys.py's MenuKeys.
 *
 * The [display_template]/[display_data]/[display_glyph] config-section
 * families and the bundled display.cfg defaults live in
 * DisplayTemplates.hpp/.cpp (ported earlier); this layer consumes them
 * through lookupDisplayTemplates().
 *
 * Upstream display.py registers only `load_config` for the bare
 * '[display]' section (ModuleKind::Singleton).
 */

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class ConfigWrapper;
class ModuleRegistry;
class Printer;
class PrinterDisplayTemplates;
class PrinterGCodeMacro;
class DisplayGroup;

///
/// Abstract LCD chip — the C++ equivalent of the upstream lcd_chip
/// objects (HD44780/ST7920/UC1701/...).  All draw calls happen between
/// clear() and flush() during PrinterLCD::screenUpdateEvent.
///
class LcdChip {
public:
    virtual ~LcdChip() = default;

    /// Upstream init() — hardware init sequence (klippy:ready).
    virtual void init() = 0;
    /// Upstream flush() — push framebuffer diffs to the chip.
    virtual void flush() = 0;
    /// Upstream write_text(x, y, data) — data is raw bytes (UTF-8).
    virtual void writeText(int x, int y, const std::string& data) = 0;
    /**
     * Upstream write_glyph(x, y, glyph_name) — returns the number of
     * character cells consumed (0 = unknown glyph, 1 = single-width,
     * 2 = double-width icon).
     */
    virtual int writeGlyph(int x, int y,
                           const std::string& glyphName) = 0;
    /// Upstream write_graphics(x, y, data) — 16 bytes, 8x16 cell.
    virtual void writeGraphics(int x, int y,
                               const std::vector<uint8_t>& data) = 0;
    /// Upstream clear().
    virtual void clear() = 0;
    /// Upstream get_dimensions() -> (columns, rows) in text cells.
    virtual std::pair<int, int> getDimensions() const = 0;
    /// Upstream set_glyphs(glyphs) — display_glyph icon tables.
    virtual void setGlyphs(
        const std::map<std::string, StatusMap>& glyphs) = 0;
};

///
/// Surface the menu engine draws on — implemented by PrinterLCD.
/// Mirrors the upstream MenuManager.display duck-type
/// (get_dimensions/draw_text/request_redraw) so tests can substitute a
/// fake surface.
///
class MenuDisplaySurface {
public:
    virtual ~MenuDisplaySurface() = default;
    /// Upstream display.get_dimensions() -> (cols, rows).
    virtual std::pair<int, int> getDimensions() const = 0;
    /**
     * Upstream display.draw_text(row, col, mixed_text, eventtime) —
     * '~glyph~' markers are expanded through the LCD chip; returns the
     * end column position.
     */
    virtual int drawText(int row, int col, const std::string& mixedText,
                         double eventtime) = 0;
    /// Upstream display.request_redraw().
    virtual void requestRedraw() = 0;
};

/**
 * @brief Upstream menu.MenuManager — registered as the 'menu' printer
 * object.  Owns the menu item tree, the navigation stack, key handling
 * (via MenuKeys), the gcode script queue, and get_status().
 */
class MenuManager : public PrinterObject {
public:
    MenuManager(ConfigWrapper& config, MenuDisplaySurface& display);

    /// Upstream get_status (printer.objects['menu']).
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override;

    /// Upstream screen_update_event — returns true while menu is active
    /// (the LCD skips the normal display-data group then).
    bool screenUpdateEvent(double eventtime);
    /// Upstream key_event(key, eventtime) — invoked by MenuKeys.
    void keyEvent(const std::string& key, double eventtime);
    /// Upstream is_running().
    bool isRunning() const { return running_; }

    /// Opaque implementation type (defined in display/Menu.cpp).
    struct Impl;
    /// Impl needs access to running_ (upstream self.running).
    friend struct Impl;
    /**
     * Internal accessor for the menu item classes (display/Menu.cpp).
     * Returns the pimpl; the pointee type is intentionally opaque here.
     */
    Impl* impl() { return impl_.get(); }

    /// Destructor out-of-line: Impl is incomplete in this header.
    ~MenuManager();

private:
    std::unique_ptr<Impl> impl_;
    MenuDisplaySurface* display_ = nullptr;
    bool running_ = false;
};

/**
 * @brief Upstream display.PrinterLCD — the '[display]' printer object.
 */
class PrinterLCD : public PrinterObject, public MenuDisplaySurface {
public:
    explicit PrinterLCD(ConfigWrapper& config);
    /**
     * Test hook: construct with a pre-built LCD chip (bypasses the
     * lcd_type config lookup which requires pins/MCU objects).
     */
    PrinterLCD(ConfigWrapper& config, std::unique_ptr<LcdChip> lcdChip);

    // -- MenuDisplaySurface -------------------------------------------------
    std::pair<int, int> getDimensions() const override;
    int drawText(int row, int col, const std::string& mixedText,
                 double eventtime) override;
    void requestRedraw() override;

    // -- LCD accessors --------------------------------------------------------
    LcdChip& lcdChip() { return *lcdChip_; }
    const LcdChip& lcdChip() const { return *lcdChip_; }
    /// Upstream draw_progress_bar — exposed to display templates as the
    /// draw_progress_bar() callable (returns "").
    std::string drawProgressBar(int row, int col, int width, double value);

    /// Upstream screen_update_event (reactor timer callback).
    double screenUpdateEvent(double eventtime);

    /// Upstream menu member (nullptr for non-'display' sections — only
    /// reachable if upstream ever gains suffixed display sections).
    MenuManager* menu() const { return menu_.get(); }

    /// Upstream get_dimensions passthrough.
    std::pair<int, int> chipDimensions() const
    {
        return lcdChip_->getDimensions();
    }

private:
    void handleReady();
    void cmdSetDisplayGroup(GcodeCommand& gcmd);
    /// Upstream DisplayGroup.show — renders the active data group.
    void showDataGroup(double eventtime);

    Printer* printer_ = nullptr;
    std::unique_ptr<LcdChip> lcdChip_;
    std::shared_ptr<MenuManager> menu_;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    PrinterDisplayTemplates* displayTemplates_ = nullptr;
    const DisplayGroup* showDataGroup_ = nullptr;
    bool redrawRequestPending_ = false;
    double redrawTime_ = 0.;
    TimerHandle screenUpdateTimer_;
};

/// Upstream display.load_config — register the '[display]' module.
void registerDisplayModules(ModuleRegistry& registry);

/// Embedded upstream klippy/extras/display/menu.cfg content.
const char* defaultMenuConfig();

} // namespace tether::klipper::host
