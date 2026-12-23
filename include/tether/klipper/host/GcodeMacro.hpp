#pragma once

/**
 * @file GcodeMacro.hpp
 * @brief Master gcode_macro module (KLIPPY-012), porting
 * klippy/extras/gcode_macro.py: the PrinterGCodeMacro support object
 * (template loading + shared render context/actions) and the per-section
 * GCodeMacro printer object.
 */

#include <expected>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "tether/klipper/KlipperError.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TemplateEngine.hpp"

namespace tether::klipper::host {

class GcodeDispatch;
class ModuleRegistry;

namespace detail {

/**
 * @brief IPrinterStatusSource adapter over Printer (upstream
 * GetStatusWrapper backing store). Created once per PrinterGCodeMacro;
 * per-render state (eventtime/cache) lives inside TemplateEngine.
 */
class PrinterStatusSource final : public IPrinterStatusSource {
public:
    explicit PrinterStatusSource(Printer& printer) : printer_(printer) {}

    std::vector<std::string> statusObjectNames() const override;
    IStatusObject* findStatusObject(std::string_view name) override;
    double monotonicTime() override;
    std::unique_ptr<IStatusPauseGuard> assertNoPause() override;

private:
    Printer& printer_;
};

} // namespace detail

/**
 * @brief Upstream PrinterGCodeMacro — registered for the bare
 * '[gcode_macro]' section; owns the shared TemplateEngine and creates the
 * common template context (printer/actions) for every macro render.
 */
class PrinterGCodeMacro : public PrinterObject {
public:
    explicit PrinterGCodeMacro(ConfigWrapper& config);

    /**
     * @brief Upstream load_template(config, option, default=None).
     * Parses and stores the template under "<section>:<option>".
     * @return The template name to pass to renderMacroTemplate().
     */
    std::string loadTemplate(ConfigWrapper& config,
                             const std::string& option,
                             std::optional<std::string> fallback = std::nullopt);

    /**
     * @brief Render a loaded template with the full upstream macro context:
     * variables, lazy printer wrapper, params, rawparams, action_* callables.
     */
    std::expected<std::string, KlipperError> renderMacroTemplate(
        const std::string& name,
        std::map<std::string, StatusValue> variables,
        const ParamMap& params, const std::string& rawparams);

    TemplateEngine& engine() { return engine_; }

    /**
     * @brief Upstream create_template_context pieces for non-macro
     * renders (display templates via output_pin's template evaluator):
     * the lazy printer status source and the shared action_* callbacks.
     */
    IPrinterStatusSource* statusSource() const { return statusSource_.get(); }
    const TemplateActions& templateActions() const { return actions_; }

private:
    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::unique_ptr<detail::PrinterStatusSource> statusSource_;
    TemplateActions actions_;
    TemplateEngine engine_;
    /// Set by action_raise_error before throwing; unwrapped back into a
    /// CommandError message so upstream "!! <msg>" output is preserved.
    std::optional<std::string> raiseErrorMsg_;
};

/**
 * @brief Upstream GCodeMacro — registered for '[gcode_macro <name>]'.
 * Registers command <NAME> (uppercased alias), the SET_GCODE_VARIABLE
 * mux entry under the raw config spelling, handles rename_existing at
 * klippy:connect, and executes the rendered template via
 * run_script_from_command.
 */
class GCodeMacro : public PrinterObject {
public:
    explicit GCodeMacro(ConfigWrapper& config);

    bool hasGetStatus() const override { return true; }
    /// Upstream get_status returns the variable_* values.
    StatusMap getStatus(double eventtime) override;

private:
    void handleConnect();
    Task<void> cmd(GcodeCommand& gcmd);
    void cmdSetGcodeVariable(GcodeCommand& gcmd);
    std::map<std::string, StatusValue> cloneVariables() const;

    std::string alias_;
    std::string configName_;   ///< raw second word (mux key spelling)
    std::optional<std::string> renameExisting_;
    std::string description_;
    std::string templateName_;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    bool inScript_ = false;
    std::map<std::string, StatusValue> variables_;
};

/// Register the 'gcode_macro' module (load_config + load_config_prefix).
void registerGcodeMacroModule(ModuleRegistry& registry);

} // namespace tether::klipper::host
