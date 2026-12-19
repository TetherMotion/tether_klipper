// Menu.cpp — master port of klippy/extras/display/menu.py +
// menu_keys.py (pinned Klipper commit ce7002b).
//
// MenuManager ('menu' printer object), the MenuElement/MenuContainer/
// MenuList/MenuInput/MenuCommand/MenuDisabled/MenuVSDList item classes,
// and MenuKeys (encoder + buttons -> key events).
//
// Template renders go through PrinterGCodeMacro's TemplateEngine with a
// per-render `menu` context entry (eventtime/back/exit/ns/event/input).
// Upstream keeps ONE context dict per screen update and mutates the
// shared `menu` sub-dict, so `event`/`input` persist across renders
// until the next update_context — mirrored here by menuEvent_/menuInput_
// members cleared in updateContext().

#include "MenuConfig.hpp"
#include "tether/klipper/host/DisplayModules.hpp"

#include <algorithm>
#include <cctype>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "tether/klipper/host/Buttons.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMacro.hpp"
#include "tether/klipper/host/PythonLiteral.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/TemplateEngine.hpp"
#include "tether/klipper/host/VirtualSdcard.hpp"

namespace tether::klipper::host {
namespace {

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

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

std::string trim(const std::string& s)
{
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos)
        return "";
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

/// Upstream MenuManager.stripliterals.
std::string stripliterals(const std::string& s)
{
    if (s.size() >= 2 &&
        ((s.front() == '"' && s.back() == '"') ||
         (s.front() == '\'' && s.back() == '\'')))
        return s.substr(1, s.size() - 2);
    return s;
}

/// Upstream MenuManager.asflat: join(splitlines) then stripliterals.
std::string asflat(const std::string& s)
{
    std::string flat;
    flat.reserve(s.size());
    for (char c : s) {
        // Python str.splitlines() boundaries we realistically see.
        if (c == '\n' || c == '\r' || c == '\v' || c == '\f')
            continue;
        flat.push_back(c);
    }
    return stripliterals(flat);
}

/// Python truthiness for StatusValue (bool() semantics).
bool statusTruthy(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> bool {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return false;
            else if constexpr (std::is_same_v<T, bool>)
                return x;
            else if constexpr (std::is_same_v<T, int64_t>)
                return x != 0;
            else if constexpr (std::is_same_v<T, double>)
                return x != 0.;
            else if constexpr (std::is_same_v<T, std::string>)
                return !x.empty();
            else
                return !x->items.empty();
        },
        v.data);
}

/// ast.literal_eval result -> float (upstream float(...)); nullopt on
/// failure (upstream ValueError path logs and yields None).
std::optional<double> statusToDouble(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> std::optional<double> {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, bool>)
                return x ? 1.0 : 0.0;
            else if constexpr (std::is_same_v<T, int64_t>)
                return static_cast<double>(x);
            else if constexpr (std::is_same_v<T, double>)
                return x;
            else if constexpr (std::is_same_v<T, std::string>) {
                try {
                    size_t used = 0;
                    double d = std::stod(x, &used);
                    if (used == x.size())
                        return d;
                } catch (...) {
                }
                return std::nullopt;
            } else
                return std::nullopt;
        },
        v.data);
}

/// Rendered-template string -> ast.literal_eval -> StatusValue.
std::optional<StatusValue> literalEval(const std::string& rendered)
{
    try {
        return parsePythonLiteral(rendered);
    } catch (const LiteralError&) {
        return std::nullopt;
    }
}

/// Python repr() for simple file names (MenuVSDList item names).
std::string pyRepr(const std::string& s)
{
    bool hasSingle = s.find('\'') != std::string::npos;
    bool hasDouble = s.find('"') != std::string::npos;
    char quote = (hasSingle && !hasDouble) ? '"' : '\'';
    std::string out;
    out.push_back(quote);
    for (char c : s) {
        if (c == quote || c == '\\')
            out.push_back('\\');
        out.push_back(c);
    }
    out.push_back(quote);
    return out;
}

// ---------------------------------------------------------------------------
// Forward declarations
// ---------------------------------------------------------------------------

class MenuElement;
class MenuContainer;
class MenuList;
class MenuInput;
class MenuCommand;
class MenuDisabled;
class MenuVSDList;
class MenuKeys;
struct MenuScript;
struct MenuItemArgs;

// ---------------------------------------------------------------------------
// End of anonymous-namespace forward declarations.
// ---------------------------------------------------------------------------
} // namespace

// ---------------------------------------------------------------------------
// MenuManager::Impl — must be defined in namespace tether::klipper::host
// (the enclosing namespace of MenuManager).
// ---------------------------------------------------------------------------

struct MenuManager::Impl {
    Impl();
    ~Impl();

    MenuManager* owner_ = nullptr;
    MenuDisplaySurface* display_ = nullptr;
    Printer* printer_ = nullptr;
    PrinterGCodeMacro* gcodeMacro_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    Reactor* reactor_ = nullptr;

    // menuitems: ns -> item (config-loaded, owned here)
    std::map<std::string, std::unique_ptr<MenuElement>> menuitems_;
    // menustack: navigation stack (non-owning)
    std::vector<MenuContainer*> menustack_;
    // children: parent ns -> ordered child ns names
    std::map<std::string, std::vector<std::string>> children_;
    std::deque<std::string> gcodeQueue_;

    MenuElement* rootItem_ = nullptr;
    MenuContainer* root_ = nullptr; ///< dynamic_cast of rootItem_
    std::string rootName_ = "__main";
    int cols_ = 0;
    int rows_ = 0;
    int timeout_ = 0;
    int timer_ = 0;
    bool reverseNav_ = false;
    double contextEventtime_ = 0.;
    /// Persistent `menu` sub-dict state (upstream shares one dict until
    /// update_context replaces it).
    std::optional<std::string> menuEvent_;
    std::optional<StatusValue> menuInput_;
    TimerHandle timerHandle_;
    int dynamicId_ = 0;
    /// Stable storage for the embedded menu.cfg ConfigFile.
    std::deque<ConfigFile> defaultConfigs_;
    std::unique_ptr<MenuKeys> menuKeys_;

    // -- setup ---------------------------------------------------------------
    void setup(ConfigWrapper& config, MenuDisplaySurface& display,
               MenuManager& owner);
    void handleReady();
    double timerEvent(double eventtime);
    void timeoutCheck(double eventtime);

    // -- events / context ------------------------------------------------------
    void sendEvent(const std::string& event, EventArgs args = {});
    void itemSendEvent(MenuElement* item, const std::string& event,
                       std::optional<StatusValue> arg = std::nullopt);
    /// Upstream update_context: fresh context dict -> menu state reset.
    void updateContext(double eventtime)
    {
        contextEventtime_ = eventtime;
        menuEvent_.reset();
        menuInput_.reset();
    }

    // -- template rendering ----------------------------------------------------
    struct RenderOpts {
        MenuElement* item = nullptr;
        /// Skip menu.input handling (input-template eval renders).
        bool skipMenuInput = false;
    };
    std::expected<std::string, KlipperError> renderTemplate(
        const std::string& tplName, const RenderOpts& opts);
    /// Upstream _run_script: run a MenuScript -> gcode text.
    std::string runMenuScript(const MenuScript& script, MenuElement& item,
                              const std::string& event);

    // -- gcode queue -------------------------------------------------------------
    void queueGcode(const std::string& script);
    void drainGcodeQueue();

    // -- navigation --------------------------------------------------------------
    void begin(double eventtime);
    void up(bool fastRate);
    void down(bool fastRate);
    void back(bool force, bool update);
    void exit(bool force);
    void press(const std::string& event);
    bool pushContainer(MenuContainer* menu);
    void keyEvent(const std::string& key, double eventtime);
    void clickCallback(double eventtime, const std::string& event);
    bool screenUpdateEvent(double eventtime);

    MenuContainer* stackPeek(int lvl = 0);
    void stackPush(MenuContainer* container);
    MenuContainer* stackPop(bool update = true);

    // -- items --------------------------------------------------------------------
    std::unique_ptr<MenuElement> menuitemFrom(
        const std::string& type, ConfigWrapper* config,
        const MenuItemArgs& args);
    void addMenuitem(const std::string& name,
                     std::unique_ptr<MenuElement> item);
    MenuElement* lookupMenuitem(const std::string& name);
    std::vector<std::string> lookupChildren(const std::string& ns);
    void loadMenuitems(ConfigWrapper& config);
    void loadConfigFile();

    StatusMap status() const;
};

// ---------------------------------------------------------------------------
// MenuManager public methods (host namespace — MenuManager members).
// ---------------------------------------------------------------------------

MenuManager::MenuManager(ConfigWrapper& config,
                         MenuDisplaySurface& display)
    : impl_(std::make_unique<Impl>())
    , display_(&display)
{
    impl_->owner_ = this;
    impl_->setup(config, display, *this);
}

MenuManager::~MenuManager() = default;

StatusMap MenuManager::getStatus(double eventtime)
{
    (void)eventtime;
    return impl_->status();
}

bool MenuManager::screenUpdateEvent(double eventtime)
{
    return impl_->screenUpdateEvent(eventtime);
}

void MenuManager::keyEvent(const std::string& key, double eventtime)
{
    impl_->keyEvent(key, eventtime);
}

namespace {

// ---------------------------------------------------------------------------
// MenuKeys (menu_keys.py)
// ---------------------------------------------------------------------------

constexpr double kLongPressDuration = 0.800;
constexpr double kMenuTimerDelay = 1.0;

class MenuKeys {
public:
    MenuKeys(ConfigWrapper& config,
             std::function<void(const std::string&, double)> callback)
        : printer_(config.getPrinter())
        , reactor_(&printer_->reactor())
        , callback_(std::move(callback))
    {
        auto obj = printer_->loadObject(config, "buttons");
        buttons_ = dynamic_cast<Buttons*>(obj.get());
        if (buttons_ == nullptr)
            throw ConfigError("buttons object has unexpected type");

        // Rotary encoder
        auto encoderPins = config.getOr("encoder_pins", std::nullopt);
        int stepsPerDetent = static_cast<int>(
            config.getChoiceOr<int, int>(
                "encoder_steps_per_detent", {{2, 2}, {4, 4}}, 4)
                .value_or(4));
        if (encoderPins.has_value()) {
            auto comma = encoderPins->find(',');
            if (comma == std::string::npos)
                throw ConfigError("Unable to parse encoder_pins");
            std::string pin1 = trim(encoderPins->substr(0, comma));
            std::string pin2 = trim(encoderPins->substr(comma + 1));
            buttons_->registerRotaryEncoder(
                pin1, pin2,
                [this](double et) { encoderCw(et); },
                [this](double et) { encoderCcw(et); },
                stepsPerDetent);
        }
        encoderFastRate_ = config.getFloatOr("encoder_fast_rate", 0.030,
                                             std::nullopt, std::nullopt,
                                             0., std::nullopt)
                               .value_or(0.030);
        lastCwEventtime_ = 0.;
        lastCcwEventtime_ = 0.;

        // Click button (state-based, push_only=False)
        isShortClick_ = false;
        clickTimer_ = reactor_->registerTimer(
            [this](double et) { return longClickEvent(et); });
        registerButton(config, "click_pin",
                       [this](double et, int state) {
                           clickCallback(et, state);
                       },
                       false);
        // Other buttons (push-only)
        registerButton(config, "back_pin",
                       [this](double et) { callback_("back", et); }, true);
        registerButton(config, "up_pin",
                       [this](double et) { callback_("up", et); }, true);
        registerButton(config, "down_pin",
                       [this](double et) { callback_("down", et); }, true);
        registerButton(config, "kill_pin",
                       [this](double et) {
                           printer_->invokeShutdown(
                               "Shutdown due to kill button!");
                       },
                       true);
    }

    ~MenuKeys()
    {
        if (clickTimer_)
            reactor_->unregisterTimer(clickTimer_);
    }

private:
    void registerButton(
        ConfigWrapper& config, const std::string& name,
        std::variant<ButtonCallback, ButtonPushCallback> callback,
        bool pushOnly)
    {
        auto pin = config.getOr(name, std::nullopt);
        if (!pin.has_value())
            return;
        const std::string analogOpt = "analog_range_" + name;
        auto analog = config.getOr(analogOpt, std::nullopt);
        if (!analog.has_value()) {
            if (pushOnly) {
                buttons_->registerButtonPush(
                    *pin, std::get<ButtonPushCallback>(callback));
            } else {
                buttons_->registerButtons(
                    {*pin}, std::get<ButtonCallback>(callback));
            }
            return;
        }
        auto range = config.getFloatList(analogOpt, ",", 2);
        double amin = range[0], amax = range[1];
        double pullup = config.getFloatOr("analog_pullup_resistor", 4700.,
                                          std::nullopt, std::nullopt,
                                          0., std::nullopt)
                            .value_or(4700.);
        if (pullup <= 0.)
            throw ConfigError("analog_pullup_resistor must be above 0");
        if (pushOnly) {
            buttons_->registerAdcButtonPush(
                *pin, amin, amax, pullup,
                std::get<ButtonPushCallback>(callback));
        } else {
            buttons_->registerAdcButton(
                *pin, amin, amax, pullup,
                std::get<ButtonCallback>(callback));
        }
    }

    void encoderCw(double eventtime)
    {
        bool fast = (eventtime - lastCwEventtime_) <= encoderFastRate_;
        lastCwEventtime_ = eventtime;
        callback_(fast ? "fast_up" : "up", eventtime);
    }
    void encoderCcw(double eventtime)
    {
        bool fast = (eventtime - lastCcwEventtime_) <= encoderFastRate_;
        lastCcwEventtime_ = eventtime;
        callback_(fast ? "fast_down" : "down", eventtime);
    }

    double longClickEvent(double eventtime)
    {
        isShortClick_ = false;
        callback_("long_click", eventtime);
        return Reactor::NEVER;
    }

    void clickCallback(double eventtime, int state)
    {
        if (state) {
            isShortClick_ = true;
            reactor_->updateTimer(clickTimer_,
                                  eventtime + kLongPressDuration);
        } else if (isShortClick_) {
            reactor_->updateTimer(clickTimer_, Reactor::NEVER);
            callback_("click", eventtime);
        }
    }

    Printer* printer_;
    Reactor* reactor_;
    std::function<void(const std::string&, double)> callback_;
    Buttons* buttons_ = nullptr;
    double encoderFastRate_ = 0.030;
    double lastCwEventtime_ = 0.;
    double lastCcwEventtime_ = 0.;
    bool isShortClick_ = false;
    TimerHandle clickTimer_;
};

// ---------------------------------------------------------------------------
// MenuScript / MenuItemArgs
// ---------------------------------------------------------------------------

struct MenuScript {
    enum class Kind { kEmpty, kTemplate, kString, kCallable } kind =
        Kind::kEmpty;
    std::string templateName; ///< kTemplate: "section:option"
    std::string text;         ///< kString
    /// kCallable: upstream script(self, context); context unused here.
    std::function<StatusValue(MenuElement& item)> callable;
};

struct MenuItemArgs {
    std::optional<int> index;
    std::optional<bool> enable;
    std::optional<std::string> name;
    std::optional<std::string> ns;
    std::optional<std::string> gcode; ///< string script (kwargs path)
    std::function<StatusValue(MenuElement&)> gcodeCallable;
    /// kwargs 'populate' callback (MenuContainer).
    std::function<void(MenuContainer&)> populateCb;
    // MenuInput kwargs
    std::optional<std::string> input;
    std::optional<double> inputMin;
    std::optional<double> inputMax;
    std::optional<double> inputStep;
    std::optional<bool> realtime;
};

// ---------------------------------------------------------------------------
// MenuElement
// ---------------------------------------------------------------------------

class MenuElement {
public:
    MenuElement(MenuManager& manager, ConfigWrapper* config,
                const MenuItemArgs& args)
        : manager_(manager)
    {
        index_ = args.index;
        enable_ = args.enable.value_or(true);
        nameValue_ = args.name;
        if (config != nullptr) {
            // index: config.getint('index', self._index)
            std::optional<int64_t> idxFallback;
            if (index_.has_value())
                idxFallback = static_cast<int64_t>(*index_);
            auto idx = config->getIntOr("index", idxFallback);
            if (idx.has_value())
                index_ = static_cast<int>(*idx);
            else
                index_.reset();
            // name template (fallback = kwarg name)
            nameTpl_ = impl().gcodeMacro_->loadTemplate(
                *config, "name", nameValue_);
            // enable: getboolean or template
            try {
                auto eb = config->getBoolOr("enable", enable_);
                if (eb.has_value())
                    enable_ = *eb;
            } catch (const ConfigError&) {
                enableTpl_ = impl().gcodeMacro_->loadTemplate(
                    *config, "enable");
            }
            // ns: everything after the first word of the section name
            auto words = splitWords(config->getName());
            std::string ns;
            for (size_t i = 1; i < words.size(); ++i) {
                if (i > 1)
                    ns += ' ';
                ns += words[i];
            }
            ns_ = trim(ns);
        } else {
            std::string id = args.ns.value_or("");
            if (id.empty()) {
                id = "__menu_" + std::to_string(
                                    impl().dynamicId_++);
            }
            ns_ = "menu " + id;
        }
    }

    virtual ~MenuElement() = default;

    MenuManager& manager() { return manager_; }
    MenuManager::Impl& impl() { return *manager_.impl(); }

    /// Upstream init() — invoked by the factory and again by
    /// _insert_item; NOT called from the constructor (C++ cannot
    /// virtual-dispatch during base construction the way Python does).
    virtual void init() {}

    virtual bool isEditing() const { return false; }
    virtual bool isScrollable() const { return true; }
    virtual bool isContainer() const { return false; }

    virtual bool isEnabled()
    {
        if (enableTpl_.has_value()) {
            auto r = impl().renderTemplate(*enableTpl_, {this});
            if (!r)
                throw ConfigError("menu enable template error: " +
                                  r.error().message());
            auto lit = literalEval(*r);
            if (!lit)
                throw ConfigError("menu enable value evaluation error");
            return statusTruthy(*lit);
        }
        return enable_;
    }

    virtual void startEditing() {}
    virtual void stopEditing() {}
    virtual void select() { resetScroller(); }

    virtual void heartbeat(double eventtime)
    {
        lastHeartbeat_ = eventtime;
        if (eventtime >= scrollNext_) {
            scrollNext_ = eventtime + 0.5;
            if (!isEditing())
                updateScroller();
        }
    }

    std::string renderName(bool selected)
    {
        std::string name = renderNameInternal();
        if (selected && scrollPos_.has_value()) {
            name = sliceName(name, *scrollPos_);
        } else {
            resetScroller();
        }
        return name;
    }

    std::string getNs(const std::string& name = ".")
    {
        std::string n = trim(name);
        std::string result;
        if (n.rfind("..", 0) == 0) {
            // parent of ns + name[2:]
            auto words = splitWords(ns_);
            std::string parent;
            for (size_t i = 0; i + 1 < words.size(); ++i) {
                if (!parent.empty())
                    parent += ' ';
                parent += words[i];
            }
            result = parent;
            std::string rest = trim(n.substr(2));
            if (!rest.empty()) {
                if (!result.empty())
                    result += ' ';
                result += rest;
            }
        } else if (!n.empty() && n.front() == '.') {
            result = ns_;
            std::string rest = trim(n.substr(1));
            if (!rest.empty())
                result += " " + rest;
        } else {
            result = n;
        }
        return trim(result);
    }

    void sendEvent(const std::string& event,
                   std::optional<StatusValue> arg = std::nullopt)
    {
        impl().itemSendEvent(this, event, std::move(arg));
    }

    const MenuScript* getScript(const std::string& name) const
    {
        auto it = scripts_.find(name);
        if (it == scripts_.end())
            return nullptr;
        return &it->second;
    }

    /**
     * Upstream run_script(name, **kwargs). Returns the rendered script
     * text ("" when the script produced none).
     */
    std::string runScript(const std::string& name,
                          std::optional<std::string> event = std::nullopt,
                          bool renderOnly = false)
    {
        std::string result;
        auto it = scripts_.find(name);
        if (it != scripts_.end()) {
            std::string ev = event.value_or(name);
            result = impl().runMenuScript(it->second, *this, ev);
        }
        if (!renderOnly) {
            impl().queueGcode(result);
            handleScript(name);
        }
        return result;
    }

    /// Upstream handle_script_<name> hook (only MenuInput::click exists).
    virtual void handleScript(const std::string&) {}

    /// menu.input value for template contexts (MenuInput overrides).
    virtual std::optional<StatusValue> menuInputValue()
    {
        return std::nullopt;
    }

    /// Upstream need_scroller(value): true=advance, false=hold,
    /// nullopt=reset. Public so MenuList::drawContainer can drive it.
    void needScroller(std::optional<bool> value)
    {
        if (!value.has_value())
            scrollRequest_ = kScrollNone;
        else
            scrollRequest_ = *value ? kScrollTrue : kScrollFalse;
    }

    std::string cursor() const { return std::string(1, cursor_); }
    const std::optional<int>& index() const { return index_; }
    const std::string& ns() const { return ns_; }

protected:
    void loadScriptFromConfig(ConfigWrapper& config,
                              const std::string& name,
                              std::optional<std::string> option =
                                  std::nullopt)
    {
        const std::string opt = option.value_or(name);
        MenuScript script;
        script.kind = MenuScript::Kind::kTemplate;
        script.templateName =
            impl().gcodeMacro_->loadTemplate(config, opt, "");
        scripts_[name] = std::move(script);
    }

    void loadScriptFromArgs(const MenuItemArgs& args,
                            const std::string& name)
    {
        MenuScript script;
        if (args.gcodeCallable) {
            script.kind = MenuScript::Kind::kCallable;
            script.callable = args.gcodeCallable;
        } else if (args.gcode.has_value()) {
            script.kind = MenuScript::Kind::kString;
            script.text = *args.gcode;
        } else {
            script.kind = MenuScript::Kind::kEmpty;
        }
        scripts_[name] = std::move(script);
    }

    /// Upstream _render_name (template or literal name -> asflat).
    std::string renderNameInternal()
    {
        if (nameTpl_.has_value()) {
            auto r = impl().renderTemplate(*nameTpl_, {this});
            if (r)
                return asflat(*r);
            return "";
        }
        return asflat(nameValue_.value_or(""));
    }

    /// Upstream __slice_name: slice by display unit (~glyph~ = 1 unit,
    /// each other char = 1 unit).
    static std::string sliceName(const std::string& name, int index)
    {
        // Find the string offset of unit `index`.
        int unit = 0;
        size_t i = 0;
        while (i < name.size()) {
            if (unit == index)
                return name.substr(i);
            if (name[i] == '~') {
                size_t end = name.find('~', i + 1);
                if (end != std::string::npos) {
                    // ~..~ glyph token = one unit
                    i = end + 1;
                    ++unit;
                    continue;
                }
            }
            ++i;
            ++unit;
        }
        return "";
    }

    void updateScroller()
    {
        if (!scrollPos_.has_value() && scrollRequest_ == kScrollTrue) {
            scrollPos_ = 0;
        } else if (scrollRequest_ == kScrollTrue) {
            ++(*scrollPos_);
            scrollRequest_ = kScrollFalse;
        } else if (scrollRequest_ == kScrollFalse) {
            // hold scroll position
        } else if (scrollRequest_ == kScrollNone) {
            resetScroller();
        }
    }

    void resetScroller()
    {
        scrollPos_.reset();
        scrollRequest_ = kScrollFalse;
    }

    static constexpr int kScrollFalse = 0;
    static constexpr int kScrollTrue = 1;
    static constexpr int kScrollNone = 2;

    MenuManager& manager_;
    char cursor_ = '>';
    std::optional<int> index_;
    bool enable_ = true;
    std::optional<std::string> enableTpl_;
    std::optional<std::string> nameValue_;
    std::optional<std::string> nameTpl_;
    std::string ns_;
    std::map<std::string, MenuScript> scripts_;
    std::optional<double> lastHeartbeat_;
    std::optional<int> scrollPos_;
    int scrollRequest_ = kScrollFalse;
    double scrollNext_ = 0.;
};

// ---------------------------------------------------------------------------
// MenuDisabled / MenuCommand / MenuInput
// ---------------------------------------------------------------------------

class MenuDisabled : public MenuElement {
public:
    MenuDisabled(MenuManager& manager, ConfigWrapper* config,
                 const MenuItemArgs& args)
        : MenuElement(manager, config, withEmptyName(args))
    {
    }

    bool isEnabled() override { return false; }

private:
    static MenuItemArgs withEmptyName(MenuItemArgs args)
    {
        args.name = "";
        return args;
    }
};

class MenuCommand : public MenuElement {
public:
    MenuCommand(MenuManager& manager, ConfigWrapper* config,
                const MenuItemArgs& args)
        : MenuElement(manager, config, args)
    {
        if (config != nullptr)
            loadScriptFromConfig(*config, "gcode");
        else
            loadScriptFromArgs(args, "gcode");
    }
};

class MenuInput : public MenuCommand {
public:
    MenuInput(MenuManager& manager, ConfigWrapper* config,
              const MenuItemArgs& args)
        : MenuCommand(manager, config, args)
        , inputArg_(args.input)
        , inputMin_(args.inputMin.value_or(-999999.0))
        , inputMax_(args.inputMax.value_or(999999.0))
        , inputStep_(args.inputStep.value_or(1.0))
        , realtime_(args.realtime.value_or(false))
    {
        if (config != nullptr) {
            realtime_ = config->getBoolOr("realtime", realtime_)
                            .value_or(realtime_);
            inputTpl_ = impl().gcodeMacro_->loadTemplate(*config, "input");
            inputMinTpl_ = impl().gcodeMacro_->loadTemplate(
                *config, "input_min",
                std::to_string(inputMin_));
            inputMaxTpl_ = impl().gcodeMacro_->loadTemplate(
                *config, "input_max",
                std::to_string(inputMax_));
            inputStep_ = config->getFloatOr("input_step", inputStep_,
                                            std::nullopt, std::nullopt,
                                            0., std::nullopt)
                            .value_or(inputStep_);
        }
    }

    void init() override
    {
        isDirty_ = false;
        lastChange_.reset();
        inputValue_.reset();
    }

    bool isEditing() const override { return inputValue_.has_value(); }
    bool isScrollable() const override { return false; }

    void stopEditing() override
    {
        if (!isEditing())
            return;
        inputValue_.reset();
    }

    void startEditing() override
    {
        if (isEditing())
            return;
        initValue();
    }

    void heartbeat(double eventtime) override
    {
        MenuElement::heartbeat(eventtime);
        if (isDirty_ && lastChange_.has_value() &&
            inputValue_.has_value() &&
            (eventtime - *lastChange_) > 0.250) {
            if (realtime_) {
                runScript("gcode", "change");
                runScript("change");
            }
            isDirty_ = false;
        }
    }

    std::optional<StatusValue> menuInputValue() override
    {
        if (inputValue_.has_value())
            return statusDouble(*inputValue_);
        auto v = evalValue();
        if (v.has_value())
            return statusDouble(*v);
        return statusNull();
    }

    void incValue(bool fastRate) { changeValue(fastRate, +1); }
    void decValue(bool fastRate) { changeValue(fastRate, -1); }

    void handleScript(const std::string& name) override
    {
        if (name == "click") {
            if (!isEditing())
                startEditing();
            else
                stopEditing();
        }
    }

private:
    std::optional<double> evalMin()
    {
        if (inputMinTpl_.has_value())
            return evalTemplateDouble(*inputMinTpl_);
        return inputMin_;
    }
    std::optional<double> evalMax()
    {
        if (inputMaxTpl_.has_value())
            return evalTemplateDouble(*inputMaxTpl_);
        return inputMax_;
    }
    std::optional<double> evalValue()
    {
        if (inputTpl_.has_value())
            return evalTemplateDouble(*inputTpl_);
        if (inputArg_.has_value()) {
            try {
                size_t used = 0;
                double d = std::stod(*inputArg_, &used);
                if (used == inputArg_->size())
                    return d;
            } catch (...) {
            }
        }
        return std::nullopt;
    }

    /// Upstream _eval_*: render template -> literal_eval -> float;
    /// ValueError path logs and yields None.
    std::optional<double> evalTemplateDouble(const std::string& tpl)
    {
        // skipMenuInput: upstream evaluates input_tpl against the
        // context BEFORE menu.input is updated — no recursion.
        auto r = impl().renderTemplate(tpl, {this, true});
        if (!r) {
            printerLog("Input value evaluation error");
            return std::nullopt;
        }
        auto lit = literalEval(*r);
        if (!lit) {
            printerLog("Input value evaluation error");
            return std::nullopt;
        }
        auto d = statusToDouble(*lit);
        if (!d)
            printerLog("Input value evaluation error");
        return d;
    }

    void printerLog(const std::string& msg)
    {
        if (impl().printer_)
            impl().printer_->log(msg);
    }

    void valueChanged()
    {
        lastChange_ = lastHeartbeat_;
        isDirty_ = true;
    }

    void initValue()
    {
        auto mn = evalMin();
        auto mx = evalMax();
        if (mn)
            inputMin_ = *mn;
        if (mx)
            inputMax_ = *mx;
        auto v = evalValue();
        double value = v.value_or(inputMin_);
        inputValue_ = std::min(inputMax_, std::max(inputMin_, value));
        valueChanged();
    }

    double getInputStep(bool fastRate) const
    {
        if (fastRate && inputStep_ != 0. &&
            (inputMax_ - inputMin_) / inputStep_ > 100.0)
            return 10.0 * inputStep_;
        return inputStep_;
    }

    void changeValue(bool fastRate, int dir)
    {
        if (!inputValue_.has_value())
            return;
        double last = *inputValue_;
        double step = std::abs(getInputStep(fastRate));
        *inputValue_ += dir * step;
        *inputValue_ = std::min(inputMax_, std::max(inputMin_, *inputValue_));
        if (last != *inputValue_)
            valueChanged();
    }

    std::optional<std::string> inputArg_;
    std::optional<std::string> inputTpl_;
    std::optional<std::string> inputMinTpl_;
    std::optional<std::string> inputMaxTpl_;
    double inputMin_;
    double inputMax_;
    double inputStep_;
    bool realtime_;
    bool isDirty_ = false;
    std::optional<double> lastChange_;
    std::optional<double> inputValue_;
};

// ---------------------------------------------------------------------------
// MenuContainer / MenuList / MenuVSDList
// ---------------------------------------------------------------------------

class MenuContainer : public MenuElement {
public:
    MenuContainer(MenuManager& manager, ConfigWrapper* config,
                  const MenuItemArgs& args)
        : MenuElement(manager, config, args)
        , populateCb_(args.populateCb)
    {
    }

    bool isContainer() const override { return true; }

    void init() override { parents_.clear(); }

    /// Upstream is_accepted: isinstance(item, MenuElement) — always true.
    bool isAccepted(MenuElement*) const { return true; }

    /// Upstream _names_aslist — child ns names for this container.
    virtual std::vector<std::string> namesAsList()
    {
        return {};
    }

    /// Upstream _populate hook.
    virtual void populateImpl() {}

    void addParents(MenuContainer* parent)
    {
        parents_.push_back(parent);
    }
    void addParents(const std::vector<MenuContainer*>& ps)
    {
        parents_.insert(parents_.end(), ps.begin(), ps.end());
    }

    /// Upstream assert_recursive_relation: self not in self._parents.
    void assertRecursiveRelation()
    {
        if (std::find(parents_.begin(), parents_.end(), this) !=
            parents_.end()) {
            throw ConfigError(
                "Recursive relation of '" + getNs() + "' container");
        }
    }

    void insertItem(std::variant<std::string, MenuElement*> s,
                    std::optional<int> index = std::nullopt)
    {
        MenuElement* item = nullptr;
        std::string name;
        if (std::holds_alternative<std::string>(s)) {
            name = trim(std::get<std::string>(s));
            std::string ns = getNs(name);
            item = impl().lookupMenuitem(ns);
        } else {
            item = std::get<MenuElement*>(s);
            name = item->getNs();
        }
        if (item == nullptr)
            return;
        if (!isAccepted(item))
            throw ConfigError("Menu item is not accepted!");
        item->init();
        if (auto* cont = dynamic_cast<MenuContainer*>(item)) {
            cont->addParents(parents_);
            cont->addParents(this);
            cont->assertRecursiveRelation();
        }
        if (!index.has_value()) {
            allItems_.push_back({item, name});
        } else {
            size_t pos = static_cast<size_t>(
                std::min<int>(*index,
                              static_cast<int>(allItems_.size())));
            allItems_.insert(allItems_.begin() + pos, {item, name});
        }
    }

    void populate()
    {
        allItems_.clear();
        for (const auto& name : namesAsList())
            insertItem(name);
        populateImpl();
        if (populateCb_)
            populateCb_(*this);
        // upstream send_event('populate', self) — arg is the container;
        // master event args are StatusValues, send the item ns.
        sendEvent("populate", statusString(getNs()));
    }

    void updateItems()
    {
        items_.clear();
        names_.clear();
        for (auto& [item, name] : allItems_) {
            if (item->isEnabled()) {
                items_.push_back(item);
                names_.push_back(name);
            }
        }
    }

    // -- selection ---------------------------------------------------------
    void initSelection() { selectAt(0); }

    MenuElement* selectAt(std::optional<int> index)
    {
        selected_ = index;
        MenuElement* item = selectedItem();
        if (item != nullptr)
            item->select();
        return item;
    }

    MenuElement* selectedItem()
    {
        if (selected_.has_value() && *selected_ >= 0 &&
            *selected_ < static_cast<int>(items_.size()))
            return items_[*selected_];
        return nullptr;
    }

    MenuElement* selectNext()
    {
        std::optional<int> index;
        if (!selected_.has_value()) {
            index = items_.empty() ? std::nullopt
                                   : std::optional<int>(0);
        } else if (*selected_ >= 0 &&
                   *selected_ < static_cast<int>(items_.size()) - 1) {
            index = *selected_ + 1;
        } else {
            index = *selected_;
        }
        return selectAt(index);
    }

    MenuElement* selectPrev()
    {
        std::optional<int> index;
        if (!selected_.has_value()) {
            index = items_.empty() ? std::nullopt
                                   : std::optional<int>(0);
        } else if (*selected_ > 0 &&
                   *selected_ < static_cast<int>(items_.size())) {
            index = *selected_ - 1;
        } else {
            index = *selected_;
        }
        return selectAt(index);
    }

    /// Upstream _index_of (raw index into _items or nullopt).
    std::optional<int> indexOfRaw(MenuElement* item)
    {
        auto it = std::find(items_.begin(), items_.end(), item);
        if (it != items_.end())
            return static_cast<int>(it - items_.begin());
        return std::nullopt;
    }

    /// Upstream index_of(item, look_inside).
    std::optional<int> indexOf(MenuElement* item, bool lookInside)
    {
        auto index = indexOfRaw(item);
        if (!index.has_value() && lookInside) {
            for (auto* con : items_) {
                auto* cc = dynamic_cast<MenuContainer*>(con);
                if (cc == nullptr)
                    continue;
                auto sub = cc->indexOfRaw(item);
                // upstream: `con._index_of(item)` truthy — index 0 is
                // falsy in Python, preserved here.
                if (sub.has_value() && *sub != 0) {
                    index = indexOfRaw(cc);
                    break;
                }
            }
        }
        return index;
    }

    /// Upstream draw_container — base is a no-op.
    virtual void drawContainer(int nrows, double eventtime)
    {
        (void)nrows;
        (void)eventtime;
    }

    bool isEditing() const override
    {
        for (auto* item : items_) {
            if (item->isEditing())
                return true;
        }
        return false;
    }

    void stopEditing() override
    {
        for (auto* item : items_) {
            if (item->isEditing())
                item->stopEditing();
        }
    }

    MenuElement* itemAt(size_t i) const { return items_[i]; }
    size_t itemCount() const { return items_.size(); }
    const std::optional<int>& selected() const { return selected_; }
    std::deque<std::unique_ptr<MenuElement>>& ownedItems()
    {
        return ownedItems_;
    }

protected:
    std::vector<std::pair<MenuElement*, std::string>> allItems_;
    std::vector<MenuElement*> items_;
    std::vector<std::string> names_;
    std::optional<int> selected_;
    int viewportTop_ = 0;
    std::vector<MenuContainer*> parents_;
    std::function<void(MenuContainer&)> populateCb_;
    std::deque<std::unique_ptr<MenuElement>> ownedItems_;
};

class MenuList : public MenuContainer {
public:
    MenuList(MenuManager& manager, ConfigWrapper* config,
             const MenuItemArgs& args)
        : MenuContainer(manager, config, args)
    {
        // upstream: back item gcode=_cb -> el.manager.back()
        MenuItemArgs backArgs;
        backArgs.name = "..";
        backArgs.gcodeCallable =
            [](MenuElement& el) -> StatusValue {
                el.manager().impl()->back(false, true);
                return statusNull();
            };
        itemBack_ = impl().menuitemFrom("command", nullptr, backArgs);
    }

    std::vector<std::string> namesAsList() override
    {
        return impl().lookupChildren(getNs());
    }

    void populateImpl() override
    {
        viewportTop_ = 0;
        // add back as first item
        insertItem(itemBack_.get(), 0);
    }

    void drawContainer(int nrows, double eventtime) override
    {
        auto& impl = this->impl();
        int selectedRow = -1;
        if (selected_.has_value())
            selectedRow = *selected_;
        // adjust viewport
        if (selected_.has_value()) {
            if (*selected_ >= viewportTop_ + nrows)
                viewportTop_ = *selected_ - nrows + 1;
            if (*selected_ < viewportTop_)
                viewportTop_ = *selected_;
        } else {
            viewportTop_ = 0;
        }
        // clamps viewport
        viewportTop_ = std::max(
            0, std::min(viewportTop_,
                        static_cast<int>(items_.size()) - nrows));
        try {
            int y = 0;
            // Upstream quirk: `current`/`selected` are NOT reset per row —
            // for rows beyond len(items) they keep the previous
            // iteration's values.  Preserved here.
            MenuElement* current = nullptr;
            bool selected = false;
            for (int row = viewportTop_;
                 row < viewportTop_ + nrows; ++row) {
                std::string text;
                std::string prefix;
                std::string suffix;
                if (row < static_cast<int>(items_.size())) {
                    current = items_[row];
                    selected = (row == selectedRow);
                    if (selected)
                        current->heartbeat(eventtime);
                    text = current->renderName(selected);
                    // add prefix (selection indicator)
                    if (selected && !current->isEditing())
                        prefix = current->cursor();
                    else if (selected && current->isEditing())
                        prefix = "*";
                    else
                        prefix = " ";
                    // add suffix (folder indicator)
                    if (dynamic_cast<MenuList*>(current) != nullptr)
                        suffix += ">";
                }
                // draw to display
                int plen = static_cast<int>(prefix.size());
                int slen = static_cast<int>(suffix.size());
                int width = impl.cols_ - plen - slen;
                // draw item prefix (cursor)
                int ppos = impl.display_->drawText(y, 0, prefix, eventtime);
                // draw item name (ljust to width)
                std::string padded = text;
                if (static_cast<int>(padded.size()) < width)
                    padded.append(width - padded.size(), ' ');
                int tpos = impl.display_->drawText(y, ppos, padded,
                                                   eventtime);
                // check scroller
                if (current != nullptr) {
                    if (selected && tpos > impl.cols_ &&
                        current->isScrollable()) {
                        current->needScroller(true);
                    } else {
                        current->needScroller(std::nullopt);
                    }
                }
                // draw item suffix
                if (!suffix.empty()) {
                    impl.display_->drawText(
                        y, impl.cols_ - slen, suffix, eventtime);
                }
                // next display row
                ++y;
            }
        } catch (const std::exception& e) {
            if (impl.printer_)
                impl.printer_->log(std::string("List drawing error: ") +
                                   e.what());
        }
    }

private:
    std::unique_ptr<MenuElement> itemBack_;
};

class MenuVSDList : public MenuList {
public:
    MenuVSDList(MenuManager& manager, ConfigWrapper* config,
                const MenuItemArgs& args)
        : MenuList(manager, config, args)
    {
    }

    void populateImpl() override
    {
        MenuList::populateImpl();
        auto& impl = this->impl();
        auto obj = impl.printer_->lookupObject("virtual_sdcard", nullptr);
        auto* sdcard = dynamic_cast<VirtualSdcard*>(obj.get());
        if (sdcard == nullptr)
            return;
        for (const auto& [fname, fsize] : sdcard->fileList(false)) {
            (void)fsize;
            MenuItemArgs args;
            // upstream name=repr(fname)
            args.name = pyRepr(fname);
            args.gcode = "M23 /" + fname;
            auto item = impl.menuitemFrom("command", nullptr, args);
            ownedItems().push_back(std::move(item));
            insertItem(ownedItems().back().get());
        }
    }
};

// ---------------------------------------------------------------------------
// MenuManager::Impl method definitions — these MUST live in
// namespace tether::klipper::host (outside the anonymous namespace) so
// the complete item classes above are visible to them.
// ---------------------------------------------------------------------------

} // namespace

MenuManager::Impl::Impl() = default;

void MenuManager::Impl::setup(ConfigWrapper& config,
                              MenuDisplaySurface& display,
                              MenuManager& owner)
{
    printer_ = config.getPrinter();
    reactor_ = &printer_->reactor();
    display_ = &display;
    rootName_ = config.getOr("menu_root", "__main").value_or("__main");
    auto dims = display_->getDimensions();
    cols_ = dims.first;
    rows_ = dims.second;
    timeout_ = static_cast<int>(
        config.getIntOr("menu_timeout", 0, 0, std::nullopt)
            .value_or(0));
    reverseNav_ = config.getBoolOr("menu_reverse_navigation", false)
                      .value_or(false);
    // load printer objects
    auto gcmObj = printer_->loadObject(config, "gcode_macro");
    gcodeMacro_ = dynamic_cast<PrinterGCodeMacro*>(gcmObj.get());
    if (gcodeMacro_ == nullptr)
        throw ConfigError("gcode_macro object has unexpected type");
    auto gcodeObj = printer_->lookupObject("gcode", nullptr);
    gcode_ = dynamic_cast<GcodeDispatch*>(gcodeObj.get());

    // klippy:ready -> start timer
    printer_->registerEventHandler(
        "klippy:ready",
        [this](const EventArgs&) {
            handleReady();
            return statusNull();
        });
    // key events via MenuKeys
    menuKeys_ = std::make_unique<MenuKeys>(
        config,
        [this](const std::string& key, double eventtime) {
            owner_->keyEvent(key, eventtime);
        });

    // Load local config file (embedded upstream menu.cfg), then items
    // from the main config (main sections override defaults).
    loadConfigFile();
    loadMenuitems(config);

    // Load menu root (upstream lookup_menuitem raises when missing)
    rootItem_ = lookupMenuitem(rootName_);
    root_ = dynamic_cast<MenuContainer*>(rootItem_);

    // send init event (upstream passes the manager object; master event
    // args are StatusValues — send a status snapshot)
    {
        EventArgs args;
        args.push_back(statusObject(status()));
        sendEvent("init", std::move(args));
    }
}

void MenuManager::Impl::handleReady()
{
    timerHandle_ = reactor_->registerTimer(
        [this](double eventtime) { return timerEvent(eventtime); },
        Reactor::NOW);
}

double MenuManager::Impl::timerEvent(double eventtime)
{
    timeoutCheck(eventtime);
    return eventtime + kMenuTimerDelay;
}

void MenuManager::Impl::timeoutCheck(double eventtime)
{
    (void)eventtime;
    if (owner_->isRunning() && timeout_ > 0 && root_ != nullptr) {
        if (timer_ >= timeout_) {
            exit(false);
        } else {
            ++timer_;
        }
    } else {
        timer_ = 0;
    }
}

void MenuManager::Impl::sendEvent(const std::string& event,
                                  EventArgs args)
{
    printer_->sendEvent("menu:" + event, args);
}

void MenuManager::Impl::itemSendEvent(
    MenuElement* item, const std::string& event,
    std::optional<StatusValue> arg)
{
    EventArgs args;
    if (arg.has_value())
        args.push_back(cloneStatusValue(*arg));
    sendEvent(item->getNs() + ":" + event, std::move(args));
}

// -- template rendering -------------------------------------------------------

std::expected<std::string, KlipperError>
MenuManager::Impl::renderTemplate(const std::string& tplName,
                                  const RenderOpts& opts)
{
    TemplateRenderInput input;
    input.printerStatus = gcodeMacro_->statusSource();
    input.actions = gcodeMacro_->templateActions();
    input.includeMacroParams = false;
    input.exposeRenderCallable = false;
    input.eventTime = contextEventtime_;

    // Build the 'menu' context entry (upstream context['menu'] dict).
    TemplateContextEntry menuEntry;
    menuEntry.name = "menu";
    auto addChild = [&](const std::string& name, StatusValue value) {
        TemplateContextEntry child;
        child.name = name;
        child.value = std::move(value);
        menuEntry.children.push_back(std::move(child));
    };
    auto addCallable = [&](const std::string& name,
                           TemplateCallable callable) {
        TemplateContextEntry child;
        child.name = name;
        child.callable = std::move(callable);
        menuEntry.children.push_back(std::move(child));
    };

    Impl* self = this;
    addChild("eventtime", statusDouble(contextEventtime_));
    {
        TemplateCallable back;
        back.argNames = {"force", "update"};
        back.invoke = [self](const std::vector<StatusValue>& args,
                             const StatusMap& kwargs) -> StatusValue {
            auto getArg = [&](const char* name, size_t pos,
                              bool dflt) -> bool {
                auto it = kwargs.items.find(name);
                if (it != kwargs.items.end())
                    return statusTruthy(it->second);
                if (pos < args.size() &&
                    !std::holds_alternative<std::monostate>(
                        args[pos].data))
                    return statusTruthy(args[pos]);
                return dflt;
            };
            bool force = getArg("force", 0, false);
            bool update = getArg("update", 1, true);
            self->back(force, update);
            return statusString("");
        };
        addCallable("back", std::move(back));
    }
    {
        TemplateCallable exitFn;
        exitFn.argNames = {"force"};
        exitFn.invoke = [self](const std::vector<StatusValue>& args,
                               const StatusMap& kwargs) -> StatusValue {
            bool force = false;
            auto it = kwargs.items.find("force");
            if (it != kwargs.items.end())
                force = statusTruthy(it->second);
            else if (!args.empty() &&
                     !std::holds_alternative<std::monostate>(
                         args[0].data))
                force = statusTruthy(args[0]);
            self->exit(force);
            return statusString("");
        };
        addCallable("exit", std::move(exitFn));
    }
    if (opts.item != nullptr)
        addChild("ns", statusString(opts.item->getNs()));
    // menu.event / menu.input persist across renders (upstream shares
    // the menu dict until update_context replaces it).
    if (menuEvent_.has_value())
        addChild("event", statusString(*menuEvent_));
    if (!opts.skipMenuInput) {
        if (opts.item != nullptr) {
            if (auto v = opts.item->menuInputValue()) {
                menuInput_ = cloneStatusValue(*v);
            }
        }
        if (menuInput_.has_value())
            addChild("input", cloneStatusValue(*menuInput_));
    } else if (menuInput_.has_value()) {
        // During input-template eval upstream still sees the stale
        // menu.input value.
        addChild("input", cloneStatusValue(*menuInput_));
    }

    input.extraContext.push_back(std::move(menuEntry));
    return gcodeMacro_->engine().render(tplName, input);
}

std::string MenuManager::Impl::runMenuScript(const MenuScript& script,
                                             MenuElement& item,
                                             const std::string& event)
{
    // Upstream run_script updates context['menu']['event'] for every
    // script kind (the shared dict keeps it afterwards).
    menuEvent_ = event;
    switch (script.kind) {
    case MenuScript::Kind::kEmpty:
        return "";
    case MenuScript::Kind::kString:
        return script.text;
    case MenuScript::Kind::kCallable: {
        StatusValue result = script.callable(item);
        // Upstream returns the raw object; queue_gcode only accepts str.
        if (const auto* s = std::get_if<std::string>(&result.data))
            return *s;
        return "";
    }
    case MenuScript::Kind::kTemplate: {
        RenderOpts opts;
        opts.item = &item;
        auto r = renderTemplate(script.templateName, opts);
        if (!r) {
            // Upstream template errors propagate; log and continue.
            if (printer_)
                printer_->log("menu script render error: " +
                              r.error().message());
            return "";
        }
        return *r;
    }
    }
    return "";
}

// -- gcode queue ---------------------------------------------------------------

void MenuManager::Impl::queueGcode(const std::string& script)
{
    if (script.empty())
        return;
    if (gcodeQueue_.empty()) {
        reactor_->registerCallback([this](double) {
            drainGcodeQueue();
        });
    }
    gcodeQueue_.push_back(script);
}

namespace {

Task<void> runScriptLogged(GcodeDispatch* gcode, Printer* printer,
                           std::string script)
{
    try {
        co_await gcode->runScript(script);
    } catch (const std::exception& e) {
        printer->log(std::string("Script running error: ") + e.what());
    } catch (...) {
        printer->log("Script running error");
    }
}

} // namespace

void MenuManager::Impl::drainGcodeQueue()
{
    // Upstream dispatch_gcode pops scripts synchronously; our runScript
    // is a coroutine, so drain via detached tasks preserving order.
    while (!gcodeQueue_.empty()) {
        std::string script = gcodeQueue_.front();
        gcodeQueue_.pop_front();
        if (gcode_ == nullptr)
            continue;
        auto task = runScriptLogged(gcode_, printer_, script);
        task.detach();
    }
}

// -- navigation -------------------------------------------------------------------

MenuContainer* MenuManager::Impl::stackPeek(int lvl)
{
    if (static_cast<int>(menustack_.size()) > lvl)
        return menustack_[menustack_.size() - lvl - 1];
    return nullptr;
}

void MenuManager::Impl::stackPush(MenuContainer* container)
{
    if (container == nullptr)
        throw ConfigError("Wrong type, expected MenuContainer");
    container->populate();
    MenuContainer* top = stackPeek();
    if (top != nullptr) {
        if (auto* l = dynamic_cast<MenuList*>(top))
            l->runScript("leave");
    }
    if (auto* l = dynamic_cast<MenuList*>(container))
        l->runScript("enter");
    if (!container->isEditing()) {
        container->updateItems();
        container->initSelection();
    }
    menustack_.push_back(container);
}

MenuContainer* MenuManager::Impl::stackPop(bool update)
{
    MenuContainer* container = nullptr;
    if (!menustack_.empty()) {
        container = menustack_.back();
        menustack_.pop_back();
        MenuContainer* top = stackPeek();
        if (top != nullptr) {
            if (!top->isEditing() && update) {
                top->updateItems();
                top->initSelection();
            }
            if (dynamic_cast<MenuList*>(container) != nullptr)
                container->runScript("leave");
            if (dynamic_cast<MenuList*>(top) != nullptr)
                top->runScript("enter");
        } else {
            if (dynamic_cast<MenuList*>(container) != nullptr)
                container->runScript("leave");
        }
    }
    return container;
}

void MenuManager::Impl::begin(double eventtime)
{
    menustack_.clear();
    timer_ = 0;
    if (root_ != nullptr) {
        // send begin event
        EventArgs args;
        args.push_back(statusObject(status()));
        sendEvent("begin", std::move(args));
        updateContext(eventtime);
        root_->initSelection();
        stackPush(root_);
        owner_->running_ = true;
        return;
    }
    if (rootItem_ != nullptr) {
        if (printer_)
            printer_->log("Invalid root, menu stopped!");
    }
    owner_->running_ = false;
}

void MenuManager::Impl::up(bool fastRate)
{
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        timer_ = 0;
        MenuElement* current = container->selectedItem();
        if (auto* mi = dynamic_cast<MenuInput*>(current);
            mi != nullptr && mi->isEditing()) {
            mi->decValue(fastRate);
        } else {
            if (reverseNav_)
                container->selectNext(); // reverse
            else
                container->selectPrev(); // normal
        }
    }
}

void MenuManager::Impl::down(bool fastRate)
{
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        timer_ = 0;
        MenuElement* current = container->selectedItem();
        if (auto* mi = dynamic_cast<MenuInput*>(current);
            mi != nullptr && mi->isEditing()) {
            mi->incValue(fastRate);
        } else {
            if (reverseNav_)
                container->selectPrev(); // reverse
            else
                container->selectNext(); // normal
        }
    }
}

void MenuManager::Impl::back(bool force, bool update)
{
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        timer_ = 0;
        MenuElement* current = container->selectedItem();
        if (auto* mi = dynamic_cast<MenuInput*>(current);
            mi != nullptr && mi->isEditing()) {
            if (force) {
                mi->stopEditing();
            } else {
                return;
            }
        }
        MenuContainer* parent = stackPeek(1);
        if (parent != nullptr) {
            stackPop(update);
            auto index = parent->indexOf(container, true);
            if (index.has_value())
                parent->selectAt(index);
            else if (parent->selectedItem() == nullptr)
                parent->initSelection();
        } else {
            stackPop();
            owner_->running_ = false;
        }
    }
}

void MenuManager::Impl::exit(bool force)
{
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        timer_ = 0;
        MenuElement* current = container->selectedItem();
        if (!force) {
            if (auto* mi = dynamic_cast<MenuInput*>(current);
                mi != nullptr && mi->isEditing())
                return;
        }
        if (dynamic_cast<MenuList*>(container) != nullptr)
            container->runScript("leave");
        EventArgs args;
        args.push_back(statusObject(status()));
        sendEvent("exit", std::move(args));
        owner_->running_ = false;
    }
}

bool MenuManager::Impl::pushContainer(MenuContainer* menu)
{
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        if (menu != nullptr && !container->isEditing() &&
            menu != container) {
            stackPush(menu);
            return true;
        }
    }
    return false;
}

void MenuManager::Impl::press(const std::string& event)
{
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        timer_ = 0;
        MenuElement* current = container->selectedItem();
        if (auto* cont = dynamic_cast<MenuContainer*>(current);
            cont != nullptr) {
            stackPush(cont);
        } else if (auto* mi = dynamic_cast<MenuInput*>(current);
                   mi != nullptr) {
            if (mi->isEditing())
                mi->runScript("gcode", event);
            mi->runScript(event);
        } else if (dynamic_cast<MenuCommand*>(current) != nullptr) {
            current->runScript("gcode", event);
            current->runScript(event);
        } else {
            // current is None, no selection. passthru to container
            container->runScript(event);
        }
    }
}

void MenuManager::Impl::clickCallback(double eventtime,
                                      const std::string& event)
{
    if (owner_->isRunning()) {
        press(event);
    } else {
        // lets start and populate the menu items
        begin(eventtime);
    }
}

void MenuManager::Impl::keyEvent(const std::string& key,
                                 double eventtime)
{
    if (key == "click") {
        clickCallback(eventtime, key);
    } else if (key == "long_click") {
        clickCallback(eventtime, key);
    } else if (key == "up") {
        up(false);
    } else if (key == "fast_up") {
        up(true);
    } else if (key == "down") {
        down(false);
    } else if (key == "fast_down") {
        down(true);
    } else if (key == "back") {
        back(false, true);
    }
    display_->requestRedraw();
}

bool MenuManager::Impl::screenUpdateEvent(double eventtime)
{
    // screen update
    if (!owner_->isRunning())
        return false;
    // draw menu
    updateContext(eventtime);
    MenuContainer* container = stackPeek();
    if (owner_->isRunning() && container != nullptr) {
        container->heartbeat(eventtime);
        container->drawContainer(rows_, eventtime);
    }
    return true;
}

// -- items ----------------------------------------------------------------------

std::unique_ptr<MenuElement>
MenuManager::Impl::menuitemFrom(
    const std::string& type, ConfigWrapper* config,
    const MenuItemArgs& args)
{
    std::unique_ptr<MenuElement> item;
    if (type == "disabled") {
        item = std::make_unique<MenuDisabled>(*owner_, config, args);
    } else if (type == "command") {
        item = std::make_unique<MenuCommand>(*owner_, config, args);
    } else if (type == "input") {
        item = std::make_unique<MenuInput>(*owner_, config, args);
    } else if (type == "list") {
        item = std::make_unique<MenuList>(*owner_, config, args);
    } else if (type == "vsdlist") {
        item = std::make_unique<MenuVSDList>(*owner_, config, args);
    } else {
        throw ConfigError("Choice '" + type + "' for option 'type'" +
                          " is not a valid choice");
    }
    item->init();
    return item;
}

void MenuManager::Impl::addMenuitem(
    const std::string& name, std::unique_ptr<MenuElement> item)
{
    bool existing = menuitems_.count(name) != 0;
    if (existing && printer_) {
        printer_->log("Declaration of '" + name +
                      "' hides previous menuitem declaration");
    }
    MenuElement* raw = item.get();
    menuitems_[name] = std::move(item);
    if (auto* el = dynamic_cast<MenuElement*>(raw)) {
        std::string parent = el->getNs("..");
        if (!parent.empty() && !existing) {
            auto& vec = children_[parent];
            if (el->index().has_value()) {
                size_t pos = static_cast<size_t>(std::min<int>(
                    *el->index(), static_cast<int>(vec.size())));
                vec.insert(vec.begin() + pos, el->getNs());
            } else {
                vec.push_back(el->getNs());
            }
        }
    }
}

MenuElement* MenuManager::Impl::lookupMenuitem(const std::string& name)
{
    auto it = menuitems_.find(name);
    if (it != menuitems_.end())
        return it->second.get();
    throw ConfigError("Unknown menuitem '" + name + "'");
}

std::vector<std::string>
MenuManager::Impl::lookupChildren(const std::string& ns)
{
    auto it = children_.find(ns);
    if (it != children_.end())
        return it->second;
    return {};
}

void MenuManager::Impl::loadConfigFile()
{
    // Upstream reads klippy/extras/display/menu.cfg through the
    // configfile object; we embed the same content.
    ConfigFile fc = ConfigFileReader::buildFileconfig(defaultMenuConfig(),
                                                      "menu.cfg");
    defaultConfigs_.push_back(std::move(fc));
    auto tracking =
        printer_->configObject()
            ? printer_->configObject()->accessTracking()
            : ConfigAccessTrackingPtr{};
    ConfigWrapper dconfig(printer_, &defaultConfigs_.back(), tracking,
                          "", printer_->configObject().get());
    loadMenuitems(dconfig);
}

void MenuManager::Impl::loadMenuitems(ConfigWrapper& config)
{
    for (auto& cfg : config.getPrefixSections("menu ")) {
        std::string type = cfg.get("type");
        static const std::vector<std::string> valid = {
            "disabled", "command", "input", "list", "vsdlist"};
        if (std::find(valid.begin(), valid.end(), type) == valid.end())
            throw ConfigError("Choice '" + type + "' for option 'type'" +
                              " is not a valid choice");
        MenuItemArgs args;
        auto item = menuitemFrom(type, &cfg, args);
        std::string ns = item->getNs();
        addMenuitem(ns, std::move(item));
    }
}

StatusMap MenuManager::Impl::status() const
{
    StatusMap out;
    out.items["timeout"] = statusInt(timeout_);
    out.items["running"] = statusBool(owner_->isRunning());
    out.items["rows"] = statusInt(rows_);
    out.items["cols"] = statusInt(cols_);
    return out;
}

MenuManager::Impl::~Impl() = default;

} // namespace tether::klipper::host
