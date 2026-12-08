#pragma once

/**
 * @file ModuleRegistry.hpp
 * @brief Replacement for klippy.py's dynamic `extras.<module>` imports.
 *
 * Modules are registered by their config-section first word (e.g.
 * "output_pin", "bed_mesh").  Each module may provide:
 *
 *  - a `loadConfig` factory used for bare section names ('bed_mesh'), and/or
 *  - a `loadConfigPrefix` factory used for suffixed sections
 *    ('output_pin fan').
 *
 * This mirrors upstream `load_config` / `load_config_prefix` selection in
 * Printer::load_object.
 */

#include "ConfigWrapper.hpp"
#include "PrinterObject.hpp"

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

namespace tether::klipper::host {

class ConfigWrapper;

enum class ModuleKind {
    /// Bare section name only ('bed_mesh').
    Singleton,
    /// Requires an instance suffix ('output_pin fan').
    PrefixRequired,
    /// Loadable support object (upstream files that are not user-facing
    /// modules but are still instantiated through load_object).
    Support,
};

class ModuleRegistry {
public:
    /// Factory receives the ConfigWrapper bound to the FULL section name.
    using Factory =
        std::function<std::shared_ptr<PrinterObject>(ConfigWrapper& config)>;

    struct Entry {
        ModuleKind kind = ModuleKind::Singleton;
        Factory loadConfig;        ///< bare section names; may be empty
        Factory loadConfigPrefix;  ///< 'name suffix' sections; may be empty
    };

    /**
     * Register a module. For Singleton/Support the factory becomes
     * loadConfig; for PrefixRequired it becomes loadConfigPrefix.
     */
    void registerModule(const std::string& name, ModuleKind kind,
                        Factory factory);

    /** Register both load_config and load_config_prefix factories. */
    void registerModule(const std::string& name, ModuleKind kind,
                        Factory loadConfig, Factory loadConfigPrefix);

    /// Whether a module of this name is registered (upstream: module file
    /// exists check in load_object).
    bool hasModule(const std::string& name) const;

    const Entry* find(const std::string& name) const;
    Entry* find(const std::string& name);

private:
    std::unordered_map<std::string, Entry> modules_;
};

} // namespace tether::klipper::host
