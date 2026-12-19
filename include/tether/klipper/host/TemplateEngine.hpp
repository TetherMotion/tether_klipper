/**
 * @file TemplateEngine.hpp
 * @brief Jinja2 template engine adapter for Klipper master macros.
 *
 * @details
 * This is the public, dependency-free boundary around the private Jinja2Cpp
 * implementation.  It deliberately does not expose jinja2::Value or other
 * Jinja2Cpp types so tether_klipper consumers do not need Jinja2Cpp headers.
 *
 * The engine mirrors upstream klippy's macro context:
 *   - `printer` is a lazy status wrapper, not a pre-materialized object map;
 *   - one eventtime is fixed by the first printer-object status lookup in a
 *     render and reused for the rest of that render;
 *   - object status is queried under the printer's no-pause guard and deeply
 *     materialized into template values;
 *   - `params`, `rawparams`, and macro `variable_*` values are ordinary
 *     template variables;
 *   - `action_*` functions are exposed as callable template values.
 */
#pragma once

#include "StatusTypes.hpp"
#include "tether/klipper/KlipperError.hpp"

#include <cstdint>
#include <expected>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace tether::klipper::host {

/**@brief RAII guard corresponding to klippy's reactor.assert_no_pause(). */
class IStatusPauseGuard {
public:
    virtual ~IStatusPauseGuard() = default;
};

/**
 * @brief Printer-side source used by the lazy `printer` template wrapper.
 *
 * Implementations must be called on the reactor thread while rendering macros.
 * `statusObjectNames()` may return objects without status support; the engine
 * filters them through findStatusObject()/hasGetStatus().
 */
class IPrinterStatusSource {
public:
    virtual ~IPrinterStatusSource() = default;

    /**@return Candidate printer object names that may provide status. */
    virtual std::vector<std::string> statusObjectNames() const = 0;

    /**@return Status-capable object for name, or nullptr when absent. */
    virtual IStatusObject* findStatusObject(std::string_view name) = 0;

    /**@return Current reactor monotonic time in seconds. */
    virtual double monotonicTime() = 0;

    /**@return Guard that fails if the reactor is paused while status is read. */
    virtual std::unique_ptr<IStatusPauseGuard> assertNoPause() = 0;
};

/**@brief Action callbacks exposed to templates as action_* callables. */
struct TemplateActions {
    /** action_emergency_stop(msg) — request printer shutdown. */
    std::function<void(const std::string& msg)> emergencyStop;

    /** action_respond_info(msg) — emit a gcode.info response. */
    std::function<void(const std::string& msg)> respondInfo;

    /**
     * action_raise_error(msg) — raise a command error.
     * Implementations are expected to throw; if unset the engine throws
     * std::runtime_error with the supplied message.
     */
    std::function<void(const std::string& msg)> raiseError;

    /** action_call_remote_method(method, **kwargs) — Moonraker remote call. */
    std::function<void(const std::string& method, StatusMap kwargs)> callRemoteMethod;
};

/**
 * @brief Callable exposed to templates (upstream context functions such
 * as display.draw_progress_bar and the menu dict's back/exit entries).
 * Positional arguments are bound by name; keyword arguments arrive via
 * `kwargs`. Missing arguments are passed as statusNull().
 */
struct TemplateCallable {
    /// Declared parameter names (bound by name from the call).
    std::vector<std::string> argNames;
    ///
    /// Invoke the callable. `args` holds one StatusValue per argNames
    /// entry (statusNull() when not supplied); `kwargs` holds extra
    /// keyword arguments. The returned StatusValue becomes the template
    /// result.
    ///
    std::function<StatusValue(const std::vector<StatusValue>& args,
                              const StatusMap& kwargs)>
        invoke;
};

/**
 * @brief One entry of an extra template context group. A leaf carries a
 * StatusValue; a callable carries a TemplateCallable; non-empty
 * `children` builds a nested dict (e.g. upstream's `menu` mapping which
 * mixes scalars and callables).
 */
struct TemplateContextEntry {
    std::string name;
    StatusValue value;
    std::optional<TemplateCallable> callable;
    std::vector<TemplateContextEntry> children;
};

/**@brief Per-render inputs for TemplateEngine::render(). */
struct TemplateRenderInput {
    /** Optional lazy printer status source for the `printer` variable. */
    IPrinterStatusSource* printerStatus = nullptr;

    /** Macro variables (upstream `variable_*` literals), by variable name. */
    std::map<std::string, StatusValue> variables;

    /** `params` object exposed to the template. */
    std::map<std::string, StatusValue> params;

    /** `rawparams` string exposed to the template. */
    std::string rawparams;

    /**
     * When false the `params`/`rawparams` context keys are not injected.
     * Upstream display-template renders (create_template_context) only
     * carry `printer` and `action_*`, so the output_pin template
     * evaluator sets this to false.
     */
    bool includeMacroParams = true;

    /**
     * Display-template support (upstream output_pin
     * PrinterTemplateEvaluator / klippy display.py): when true a
     * `render(name, **kwargs)` callable is exposed that renders another
     * loaded template. `resolveDisplayTemplate` maps a display_template
     * name to its (jinja template name, param_* default values); a
     * disengaged result models the upstream KeyError -> render error.
     */
    bool exposeRenderCallable = false;
    std::function<
        std::optional<std::pair<std::string,
                                std::map<std::string, StatusValue>>>(
            const std::string& name)>
        resolveDisplayTemplate;

    /** Optional action_* callbacks. Missing callbacks are not callable. */
    TemplateActions actions;

    /**
     * Fixed eventtime for printer-status lookups in this render
     * (upstream GetStatusWrapper(printer, eventtime) constructed with an
     * explicit eventtime). Disengaged = lazy monotonic time on first
     * status access (upstream eventtime=None).
     */
    std::optional<double> eventTime;

    /**
     * Extra top-level context entries supporting callables and nested
     * dicts — used by display data groups (draw_progress_bar) and the
     * menu engine (the `menu` dict with back/exit/event/ns/input).
     * Entries are merged into the render context after `variables`.
     */
    std::vector<TemplateContextEntry> extraContext;
};

/**
 * @brief Jinja2 template engine for Klipper macros.
 *
 * Templates are loaded once by name and rendered with a fresh lazy `printer`
 * wrapper per render.  Render must be called on the reactor thread.
 */
class TemplateEngine {
public:
    TemplateEngine();
    ~TemplateEngine();

    TemplateEngine(const TemplateEngine&) = delete;
    TemplateEngine& operator=(const TemplateEngine&) = delete;
    TemplateEngine(TemplateEngine&&) noexcept;
    TemplateEngine& operator=(TemplateEngine&&) noexcept;

    /**
     * @brief Parse and store a template under name.
     * @param name Template name used in diagnostics (for macros: section:option).
     * @param source Template source text.
     */
    std::expected<void, KlipperError> load(const std::string& name, const std::string& source);

    /**
     * @brief Render a previously loaded template.
     * @param name Template name passed to load().
     * @param input Variables, printer status source, and action callbacks.
     * @return Rendered text or a KlipperError describing parse/render failure.
     */
    std::expected<std::string, KlipperError> render(const std::string& name,
                                                    const TemplateRenderInput& input);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace tether::klipper::host
