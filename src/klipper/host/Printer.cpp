// SPDX-License-Identifier: Apache-2.0 OR MIT
// Printer.cpp — port of klippy.py Printer

#include "tether/klipper/host/Printer.hpp"

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/McuCommands.hpp"

#include <cctype>
#include <sstream>

namespace tether::klipper::host {
namespace {

constexpr const char* kMessageReady = "Printer is ready";
constexpr const char* kMessageStartup =
    "Printer is not ready\n"
    "The klippy host software is attempting to connect.  Please\n"
    "retry in a few moments.\n";
constexpr const char* kMessageRestart =
    "\nOnce the underlying issue is corrected, use the \"RESTART\"\n"
    "command to reload the config and restart the host software.\n"
    "Printer is halted\n";

std::vector<std::string> splitWords(const std::string& s)
{
    std::istringstream iss(s);
    std::vector<std::string> out;
    std::string w;
    while (iss >> w)
        out.push_back(w);
    return out;
}

} // namespace

Printer::Printer(Reactor& reactor, StartArgs startArgs)
    : reactor_(reactor),
      startArgs_(std::move(startArgs)),
      stateMessage_(kMessageStartup)
{
}

Printer::~Printer()
{
    // Give every object a chance to release cross-object resources while
    // all objects are still alive (mirrors upstream klippy:shutdown —
    // e.g. DualCarriages restores stepper kinematics through
    // MCUStepper::setStepperKinematics, which writes into SyncEmitters
    // owned by motion_queuing; no single destruction order satisfies all
    // such dependencies, and registration order does not match
    // dependency order: dual_carriage is created during toolhead setup
    // but its steppers register later).
    for (auto& [name, obj] : objects_)
        if (obj) obj->preDestroy();
}

// -- Object registry -------------------------------------------------------------

void Printer::addObject(const std::string& name,
                        std::shared_ptr<PrinterObject> obj)
{
    if (objectIndex_.count(name))
        throw ConfigError("Printer object '" + name + "' already created");
    objectIndex_[name] = objects_.size();
    objects_.emplace_back(name, std::move(obj));
}

std::shared_ptr<PrinterObject> Printer::lookupObject(const std::string& name)
{
    auto it = objectIndex_.find(name);
    if (it != objectIndex_.end())
        return objects_[it->second].second;
    throw ConfigError("Unknown config object '" + name + "'");
}

std::shared_ptr<PrinterObject> Printer::lookupObject(const std::string& name,
                                                     std::nullptr_t) noexcept
{
    try
    {
        return lookupObject(name);
    }
    catch (...)
    {
        return nullptr;
    }
}

std::vector<std::pair<std::string, std::shared_ptr<PrinterObject>>>
Printer::lookupObjects(std::string_view module)
{
    if (module.empty())
        return objects_;
    std::string prefix{module};
    prefix += ' ';
    std::vector<std::pair<std::string, std::shared_ptr<PrinterObject>>> out;
    auto it = objectIndex_.find(std::string(module));
    if (it != objectIndex_.end())
        out.push_back(objects_[it->second]);
    for (const auto& [name, obj] : objects_)
        if (name.rfind(prefix, 0) == 0)
            out.emplace_back(name, obj);
    return out;
}

namespace {
struct LoadGuard {
    std::unordered_set<std::string>& set;
    const std::string& key;
    LoadGuard(std::unordered_set<std::string>& s, const std::string& k)
        : set(s), key(k)
    {
    }
    bool enter()
    {
        return set.insert(key).second;
    }
    ~LoadGuard() { set.erase(key); }
};
} // namespace

std::shared_ptr<PrinterObject> Printer::loadObject(ConfigWrapper& config,
                                                   const std::string& section)
{
    return loadObjectImpl(config, section, /*hasDefault=*/false, nullptr);
}

std::shared_ptr<PrinterObject> Printer::loadObject(
    ConfigWrapper& config, const std::string& section,
    const std::shared_ptr<PrinterObject>& fallback)
{
    return loadObjectImpl(config, section, /*hasDefault=*/true, fallback);
}

std::shared_ptr<PrinterObject> Printer::loadObject(
    ConfigWrapper& config, const std::string& section, std::nullptr_t) noexcept
{
    try
    {
        return loadObjectImpl(config, section, /*hasDefault=*/true, nullptr);
    }
    catch (...)
    {
        return nullptr;
    }
}

std::shared_ptr<PrinterObject> Printer::loadObjectImpl(
    ConfigWrapper& config, const std::string& section, bool hasDefault,
    const std::shared_ptr<PrinterObject>& fallback)
{
    // Existing object -> return it (upstream first check).
    auto it = objectIndex_.find(section);
    if (it != objectIndex_.end())
        return objects_[it->second].second;

    auto words = splitWords(section);
    if (words.empty())
    {
        if (hasDefault)
            return fallback;
        throw ConfigError("Unable to load module '" + section + "'");
    }
    const std::string& moduleName = words.front();
    const bool hasSuffix = words.size() > 1;

    const ModuleRegistry::Entry* mod = registry_.find(moduleName);
    ModuleRegistry::Factory factory;
    if (mod)
        factory = hasSuffix ? mod->loadConfigPrefix : mod->loadConfig;
    if (!factory)
    {
        if (hasDefault)
            return fallback;
        throw ConfigError("Unable to load module '" + section + "'");
    }

    // Recursion guard: upstream would hit Python's recursion limit; we
    // produce a controlled config error instead.
    LoadGuard guard(loading_, section);
    if (!guard.enter())
        throw ConfigError("Recursive load_object for module '" + section +
                          "'");

    ConfigWrapper sectionConfig = config.getSection(section);
    auto obj = factory(sectionConfig);
    // Upstream assigns self.objects[section] directly (the early
    // `section in self.objects` check makes add_object's dup check
    // unreachable here).
    objectIndex_[section] = objects_.size();
    objects_.emplace_back(section, obj);
    return obj;
}

// -- Config loading -----------------------------------------------------------------

void Printer::addObjectProvider(int phase, ObjectProvider provider)
{
    objectProviders_.emplace_back(phase, std::move(provider));
}

std::shared_ptr<PrinterConfig> Printer::configObject() const
{
    if (config_)
        return config_;
    const auto it = objectIndex_.find("configfile");
    if (it == objectIndex_.end())
        return nullptr;
    return std::dynamic_pointer_cast<PrinterConfig>(
        objects_[it->second].second);
}

void Printer::readConfig()
{
    // objects['configfile'] = PrinterConfig(self)
    config_ = std::make_shared<PrinterConfig>(this);
    addObject("configfile", config_);

    ConfigWrapper config = config_->readMainConfig(startArgs_.configFile);

    // Upstream: pins.add_printer_objects(config); mcu.add_printer_objects(config)
    for (auto& [phase, provider] : objectProviders_)
        if (phase == 0)
            provider(config);

    // for section_config in config.get_prefix_sections(''):
    //     self.load_object(config, section_config.get_name(), None)
    for (auto& sectionConfig : config.getPrefixSections(""))
        loadObject(config, sectionConfig.getName(),
                   std::shared_ptr<PrinterObject>{});

    // Upstream: toolhead.add_printer_objects(config) (phase 1)
    for (auto& [phase, provider] : objectProviders_)
        if (phase == 1)
            provider(config);

    // Validate unused options against loaded object names.
    std::vector<std::pair<std::string, std::string>> validNames;
    validNames.reserve(objects_.size());
    for (const auto& [name, obj] : objects_)
        validNames.emplace_back(name, "");
    config_->checkUnusedOptions(*config.fileconfig(), validNames);
}

// -- Events ----------------------------------------------------------------------------

void Printer::registerEventHandler(const std::string& event,
                                   EventCallback cb)
{
    eventHandlers_[event].push_back(std::move(cb));
}

std::vector<StatusValue> Printer::sendEvent(const std::string& event,
                                            const EventArgs& args)
{
    std::vector<StatusValue> results;
    auto it = eventHandlers_.find(event);
    if (it == eventHandlers_.end())
        return results;
    // Upstream iterates a snapshot-free list; handlers may register new
    // handlers — copy the vector to match list() semantics safely.
    auto handlers = it->second;
    results.reserve(handlers.size());
    for (auto& cb : handlers)
        results.push_back(cb(args));
    return results;
}

void Printer::sendEventWhile(const std::string& event,
                             const std::function<bool()>& continueWhile,
                             const EventArgs& args)
{
    auto it = eventHandlers_.find(event);
    if (it == eventHandlers_.end())
        return;
    auto handlers = it->second;
    for (auto& cb : handlers)
    {
        if (!continueWhile())
            return;
        cb(args);
    }
}

void Printer::addProbeResultAdjuster(
    std::function<void(std::vector<ProbeResult>&)> adjuster)
{
    probeResultAdjusters_.push_back(std::move(adjuster));
}

void Printer::applyProbeResultAdjusters(
    std::vector<ProbeResult>& results) const
{
    for (const auto& adjuster : probeResultAdjusters_)
        adjuster(results);
}

// -- Lifecycle / shutdown ---------------------------------------------------------------

void Printer::setState(const std::string& msg)
{
    // Upstream _set_state: only replaces ready/startup messages.
    if (stateMessage_ == kMessageReady || stateMessage_ == kMessageStartup)
        stateMessage_ = msg;
    if (msg != kMessageReady && startArgs_.debuginput.has_value())
        requestExit(exit_reason::kErrorExit);
}

void Printer::invokeShutdown(const std::string& msg,
                             const EventArgs& details)
{
    if (inShutdown_)
        return;
    if (logSink_)
        logSink_("Transition to shutdown state: " + msg);
    inShutdown_ = true;
    setState(msg);
    auto guard = reactor_.assertNoPause();
    sendEvent("klippy:shutdown", EventArgs{});
    EventArgs analyzeArgs;
    analyzeArgs.push_back(statusString(msg));
    for (auto& d : details)
        analyzeArgs.push_back(cloneStatusValue(d));
    // Upstream passes (msg, details) as two params.
    sendEvent("klippy:analyze_shutdown", std::move(analyzeArgs));
}

void Printer::invokeAsyncShutdown(const std::string& msg, EventArgs details)
{
    // std::function requires a copyable callable; EventArgs is move-only,
    // so share ownership of the details payload.
    auto det = std::make_shared<EventArgs>(std::move(details));
    reactor_.registerAsyncCallback(
        [this, msg = std::move(msg), det](double) {
            invokeShutdown(msg, *det);
        });
}

void Printer::requestExit(const std::string& result)
{
    if (!runResult_.has_value())
        runResult_ = result;
    reactor_.stop();
}

void Printer::updateErrorMsg(const std::string& oldMsg,
                             const std::string& newMsg)
{
    // Upstream update_error_msg: no-op unless the current state message
    // still equals oldmsg and neither message is a ready/startup sentinel.
    if (stateMessage_ != oldMsg || stateMessage_ == kMessageReady ||
        stateMessage_ == kMessageStartup || newMsg == kMessageReady ||
        newMsg == kMessageStartup)
        return;
    stateMessage_ = newMsg;
    log(newMsg);
}

std::pair<std::string, std::string> Printer::stateMessage() const
{
    std::string category;
    if (stateMessage_ == kMessageReady)
        category = "ready";
    else if (stateMessage_ == kMessageStartup)
        category = "startup";
    else if (inShutdown_)
        category = "shutdown";
    else
        category = "error";
    return {stateMessage_, category};
}

void Printer::setRolloverInfo(const std::string& name,
                              const std::optional<std::string>& info,
                              bool log)
{
    if (info)
        rolloverInfo_[name] = *info;
    else
        rolloverInfo_.erase(name);
    if (rolloverForwarder_)
        rolloverForwarder_(name, info);
    if (log && info && logSink_)
        logSink_(*info);
}

// -- Connect-phase error mapping (upstream Printer._connect except-chain) --------

namespace {

void notifyMcuError(Printer& printer, const std::string& state,
                    const std::string& error)
{
    EventArgs args;
    args.push_back(statusString(state));
    StatusMap err;
    err.items["error"] = statusString(error);
    args.push_back(statusObject(std::move(err)));
    printer.sendEvent("klippy:notify_mcu_error", args);
}

} // namespace

void reportConnectFailure(Printer& printer, std::exception_ptr ep)
{
    try
    {
        std::rethrow_exception(ep);
    }
    catch (const ConfigError& e)
    {
        // configfile.error / pins.error
        printer.log(std::string("Config error: ") + e.what());
        printer.setState(std::string(e.what()) + "\n" + kMessageRestart);
    }
    catch (const McuCommandError& e)
    {
        // msgproto.error
        printer.setState("Protocol error");
        notifyMcuError(printer, "Protocol error", e.what());
    }
    catch (const EnumerationError& e)
    {
        printer.setState("Protocol error");
        notifyMcuError(printer, "Protocol error", e.what());
    }
    catch (const McuError& e)
    {
        // mcu.error
        printer.setState("MCU error during connect");
        notifyMcuError(printer, "MCU error during connect", e.what());
    }
    catch (const std::exception& e)
    {
        printer.setState("Internal error during connect: " +
                         std::string(e.what()) + "\n" + kMessageRestart);
    }
    catch (...)
    {
        printer.setState(std::string("Internal error during connect: "
                                     "unknown\n") +
                         kMessageRestart);
    }
}

} // namespace tether::klipper::host
